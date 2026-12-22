//
//  SessionDetail.swift
//  PhoneVIO
//
//  The page of one recording, and the only place its results are shown: opened from the
//  list, and put over the recording screen when a recording stops. From the top: the engine
//  (Our VIO, or ARKit to compare), its map and path, a verdict in words, the numbers, the
//  button to compute; then the video, upright, and what the recording itself is like.
//

import SwiftUI
import AVKit

/// The results of one recording as the page shows them, one state per engine, and the
/// computation behind them (ResultCoordinator in Guidance/Results.swift).
final class ResultModel: ObservableObject, ResultDisplay {
    struct State {
        var summary: MapSummary?
        var progress: Double?
        var stage: String?     // the long step the computation is in (the whole fit's rounds)
        var failure: String?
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
    /// The video of the page and the moment it shows. Not published from here: only the
    /// map and the video look at it, ten times a second, and the rest of the page stays as it is.
    let video = VideoLink()
    private var laid: [String: [SIMD3<Float>]] = [:]
    @Published private(set) var loaded: Bool
    private var coordinator: ResultCoordinator?
    private var loading = false
    /// The pages to choose from: ours, and ARKit's path to compare with.
    let engines = ResultEngine.allCases
    /// The stretch the recording is cut to (Odometry/RecordingTrim.swift), nil for the whole
    /// recording. The page's results are those of the stretch then.
    @Published private(set) var trim: RecordingTrim?
    /// Engines to compute once what is stored has been read (after a new trim).
    private var computeAfterLoad: [ResultEngine] = []
    /// The map filled in from the mesh between its points (Guidance/DenseCloud.swift), per
    /// engine, for the result it was made from (its revision). Only for display and map_dense.ply.
    @Published private(set) var dense: [ResultEngine: (revision: Int, cloud: DenseCloud.Result)] = [:]
    private var densifying: Set<ResultEngine> = []
    /// The revision of the result each engine's stored path was read for.
    private var trackRevision: [ResultEngine: Int] = [:]

    init(directory: URL, afterRecording: Bool = false) {
        self.directory = directory
        self.afterRecording = afterRecording
        trim = RecordingTrim.of(directory)
        loaded = afterRecording
        if afterRecording { readRecording() }
    }

    deinit { coordinator?.cancel() }

    func state(_ engine: ResultEngine) -> State { states[engine] ?? State() }

    /// Whether some engine's result is stored with the recording.
    var hasSavedResult: Bool { states.values.contains { $0.summary?.saved ?? false } }

    /// Reads what is stored with the recording. Nothing is computed.
    func load() {
        guard !loaded, !loading else { return }
        loading = true
        let directory = self.directory
        DispatchQueue.global(qos: .userInitiated).async {
            // A video whose pieces were not joined (the app ended first, or the disk was full) is
            // joined now; pieces left after a join are deleted (VideoEncoder.swift).
            VideoEncoder.recoverPieces(in: directory, inUse: DuringRecording.holds(directory))
            var found: [(ResultEngine, MapSummary)] = []
            // A recording whose full result was never computed still has the preview from its recording.
            if let own = storedSummary(directory) ?? storedSummary(directory, prefix: "live_") { found.append((.own, own)) }
            if let arkit = arkitSummary(directory) { found.append((.arkit, arkit)) }
            let quality = RecordingQuality(directory: directory)
            let facts = RecordingFacts(directory: directory)
            let frames = FrameTable(directory: directory)
            DispatchQueue.main.async {
                for (engine, summary) in found where self.state(engine).summary == nil { self.show(summary, engine: engine) }
                self.quality = quality
                self.facts = facts
                self.frames = frames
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
        dense = [:]
        loaded = false
        loading = false
        load()
    }

    func compute(_ engine: ResultEngine) {
        if coordinator == nil { coordinator = ResultCoordinator(view: self, directory: directory, waitForVideo: afterRecording ? 20 : 0) }
        coordinator?.compute(engine)
    }

    /// Stops what runs and drops what waits; results already there stay.
    func cancel() {
        coordinator?.cancel()
        coordinator = nil
        if afterRecording { DuringRecording.cancel(directory) }   // a tracker the pass did not take stops
        for engine in Array(states.keys) {
            states[engine]?.progress = nil
            states[engine]?.stage = nil
        }
    }

    /// The recording's own logs. They are complete once the recording has stopped.
    private func readRecording() {
        let directory = self.directory
        DispatchQueue.global(qos: .userInitiated).async {
            let quality = RecordingQuality(directory: directory)
            let facts = RecordingFacts(directory: directory)
            let frames = FrameTable(directory: directory)
            DispatchQueue.main.async {
                self.quality = quality
                self.facts = facts
                self.frames = frames
            }
        }
    }

    /// An engine's path as stored, with its times.
    /// Fills in the map of `engine`'s full result from the mesh between its points, once per
    /// result, away from the main thread; ours is also written as map_dense.ply beside map.ply.
    /// Needs the stored path and the frames' intrinsics. Nothing of the result changes.
    func densify(_ engine: ResultEngine) {
        let now = state(engine)
        guard now.full, let shot = now.summary?.shot, shot.points.count >= 3, let track = tracks[engine],
              trackRevision[engine] == now.revision,
              let frames = frames, !densifying.contains(engine), dense[engine]?.revision != now.revision else { return }
        densifying.insert(engine)
        let revision = now.revision, directory = self.directory
        DispatchQueue.global(qos: .utility).async {
            var views: [DenseCloud.View] = []
            for k in track.t.indices {
                let f = frames.index(at: track.t[k])
                views.append(DenseCloud.View(p: track.p[k], q: track.q[k], fx: frames.fx[f], fy: frames.fy[f], cx: frames.cx[f], cy: frames.cy[f]))
            }
            let cloud = DenseCloud.build(points: shot.points, colors: shot.colors, views: views, metric: shot.metric)
            if engine == .own && !cloud.points.isEmpty {
                try? plyText(cloud.points.map { V3($0) }, colors: cloud.colors)
                    .write(to: resultsFolder(directory).appendingPathComponent("map_dense.ply"), atomically: true, encoding: .utf8)
            }
            DispatchQueue.main.async {
                self.densifying.remove(engine)
                // A newer result came meanwhile: that one is filled when asked for.
                if self.state(engine).revision == revision { self.dense[engine] = (revision, cloud) }
            }
        }
    }

    private func readTrack(_ engine: ResultEngine) {
        let directory = self.directory, revision = state(engine).revision
        DispatchQueue.global(qos: .userInitiated).async {
            let track = PathTrack(directory: directory, engine: engine)
            DispatchQueue.main.async {
                self.tracks[engine] = track
                self.trackRevision[engine] = revision
                // Ours is filled in at once, so that map_dense.ply is there and the switch is quick.
                if engine == .own { self.densify(engine) }
            }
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

    /// The moment the video shows, on the clock of the frames and paths: the time of the row of
    /// the picture shown, picture k being row k (Guidance/VideoFrameClock.swift, `VideoPictureTimes`),
    /// and the rest of the moment past that picture. Until the pictures' times are read, or if they
    /// do not pair with the rows, video seconds are taken as seconds since the first row.
    func recordingTime(video seconds: Double) -> Double? {
        guard let frames = frames, let first = frames.t.first else { return nil }
        guard let pictures = video.pictureTimes, pictures.count == frames.t.count else { return first + seconds }
        let k = nearest(pictures, seconds)
        return frames.t[k] + seconds - pictures[k]
    }

    /// The other way: where in the video a moment of the recording is.
    func videoTime(recording t: Double) -> Double? {
        guard let frames = frames, let first = frames.t.first else { return nil }
        guard let pictures = video.pictureTimes, pictures.count == frames.t.count else { return t - first }
        let k = frames.index(at: t)
        return pictures[k] + t - frames.t[k]
    }

    /// The index of the value in `sorted` nearest to `x`.
    private func nearest(_ sorted: [Double], _ x: Double) -> Int {
        var lo = 0, hi = sorted.count - 1
        while hi - lo > 1 {
            let mid = (lo + hi) / 2
            if sorted[mid] <= x { lo = mid } else { hi = mid }
        }
        return abs(sorted[lo] - x) <= abs(sorted[hi] - x) ? lo : hi
    }

    // MARK: ResultDisplay

    func show(_ summary: MapSummary, engine: ResultEngine) {
        var now = state(engine)
        if summary.preview && now.full { return }   // the preview came after the full result
        now.summary = summary
        now.revision += 1
        if !summary.preview { now.progress = nil; now.stage = nil; now.failure = nil }
        states[engine] = now
        if !summary.stored { readRecording() }
        if !summary.preview { readTrack(engine) }   // the full result is in its files by now
    }

    func show(progress: Double, engine: ResultEngine) {
        var now = state(engine)
        now.progress = progress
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
        now.failure = failure
        states[engine] = now
    }

    // MARK: Wording

    /// One line on where an engine's result stands.
    func status(_ engine: ResultEngine) -> String {
        let now = state(engine)
        if let progress = now.progress {
            if engine == .arkit { return "Reading ARKit's path." }
            return String(format: "Computing the full result: %.0f %%", 100 * progress)
                + (now.stage.map { ", " + $0 + "." } ?? ".")
                + (now.summary == nil ? "" : now.full ? " The earlier result is shown." : " The preview is shown.")
        }
        if let failure = now.failure { return "Not computed: \(failure)." }
        if now.full {
            return engine == .arkit ? "ARKit's path, as recorded."
                : "Full result" + ((now.summary?.stored ?? false) ? ", computed earlier." : ".")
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
    }
}

extension ResultEngine {
    /// The colour of its path wherever several are drawn together.
    var colour: UIColor {
        switch self {
        case .own: return .systemOrange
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
            let poses = readStoredTrajectory(resultsFolder(directory).appendingPathComponent("trajectory.txt"))
            t = poses.map { $0.ns * 1e-9 }; p = poses.map { $0.p }; q = poses.map { $0.q }
        }
        if t.count < 2 { return nil }
    }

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
    /// The frame shown, for what is drawn over the video (Guidance/VideoFrameClock.swift).
    let frames = VideoFrameClock()
    /// When each picture is shown, s into the video, in order; nil until read.
    @Published private(set) var pictureTimes: [Double]?

    /// Reads when each picture of the recording's video is shown, away from the main thread.
    func readPictureTimes(_ directory: URL) {
        guard pictureTimes == nil else { return }
        Task.detached(priority: .utility) {
            let times = await VideoPictureTimes.read(directory.appendingPathComponent("rgb.mp4"))
            await MainActor.run { self.pictureTimes = times }
        }
    }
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
        frames.attach(to: player.currentItem)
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
    @State private var showingTrim = false
    @AppStorage(ResultSettings.ownLoopClosingKey) private var loopClosing = true
    @Environment(\.horizontalSizeClass) private var horizontalSize
    @Environment(\.verticalSizeClass) private var verticalSize

    /// `onDelete` removes the recording. `onDone` is set right after a recording: the page then
    /// has a Done button in place of the back button, which ends the computing and closes it.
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

    /// Two columns where the window is wide: an iPhone held sideways (compact height) or an
    /// iPad's full-size window (regular width). The size classes decide, as in Apple's own
    /// apps; one column otherwise, also in a narrow iPad window (Split View, Slide Over).
    private var twoColumns: Bool { verticalSize == .compact || horizontalSize == .regular }

    var body: some View {
        ScrollView {
            Group {
                if twoColumns {
                    VStack(alignment: .leading, spacing: 14) {
                        if let summary = state.summary { VerdictView(summary: summary, quality: model.quality).id(engine) }
                        // Map and video side by side on a wide screen (21 Dec 2026), the picture fitted
                        // into the map's height; under them the figures.
                        HStack(alignment: .top, spacing: 20) {
                            MapPanel(model: model, video: model.video)
                                .frame(maxWidth: .infinity)
                            if !RecordingPage.previewWithoutVideo {
                                VideoCard(model: model, video: model.video, heightShare: MapPanel.heightShare)
                                    .frame(maxWidth: .infinity)
                            }
                        }
                        figures
                    }
                } else {
                    VStack(alignment: .leading, spacing: 14) {
                        pictures
                        figures
                    }
                }
            }
            .padding(16)
        }
        .defaultScrollAnchor(RecordingPage.previewFromBottom ? .bottom : .top)
        .background(Color.appBackground.ignoresSafeArea())
        .navigationTitle(title)
        .navigationBarTitleDisplayMode(.inline)
        // Right after a recording, Done takes the back button's place: it ends the computing
        // and closes the page (a swipe back would leave it running).
        .navigationBarBackButtonHidden(onDone != nil)
        .toolbar {
            ToolbarItem(placement: .principal) { titleButton(.heading) }
            ToolbarItemGroup(placement: .topBarTrailing) {
                exportButton
                deleteButton
                if let onDone = onDone { Button(action: onDone) { Text("Done").tutorialTarget(.doneButton) }.buttonStyle(.borderedProminent) }
            }
        }
        .sheet(isPresented: $showingExport) {
            // No trimming in this version of the app (18 Dec 2026): no way to the trim editor.
            ExportView(directory: model.directory) { showingExport = false }
        }
        .confirmsDeletingRecording(isPresented: $confirmingDelete, delete: delete)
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

    /// The verdict and the map, on a tall screen (on a wide one the page lays them out itself).
    @ViewBuilder private var pictures: some View {
        // No switch to a page of ARKit's own (21 Dec 2026): ARKit is the blue path on the map, shown
        // or hidden from the legend, and its comparison is in the details.
        if let summary = state.summary { VerdictView(summary: summary, quality: model.quality).id(engine) }
        MapPanel(model: model, video: model.video).tutorialTarget(.resultMap)
    }

    /// The figures, the computing and the details: under the map (and the video on a wide screen).
    @ViewBuilder private var figures: some View {
        if let summary = state.summary {
            ResultTiles(summary: summary)
        }
        computing
        if engine == .own && model.loaded {
            // The settings' loop-closing switch, also here (18 Dec 2026): a change computes the result again.
            Toggle("Loop closing", isOn: Binding(get: { loopClosing }, set: { loopClosing = $0; model.compute(.own) }))
                .disabled(state.progress != nil)
        }
        if let summary = state.summary {
            PageHeading("Details")
            ResultDetails(sections: summary.sections).id(engine)
        }
        if !RecordingPage.previewWithoutVideo {
            if !twoColumns {
                PageHeading("Video")
                VideoCard(model: model, video: model.video, heightShare: MapPanel.heightShare)
            }
            PageHeading("Recording")
            details
        }
        if engine == .own { NavigationLink("Inside \(MethodNames.own)") { StoryPage() }.textStyle(.label, .accent) }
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
        Button { showingExport = true } label: { Image(systemName: "square.and.arrow.up").tutorialTarget(.exportButton) }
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

    // MARK: Computing

    /// Where the result stands, and the one thing to do about it.
    private var computing: some View {
        let busy = state.progress != nil
        return VStack(alignment: .leading, spacing: 8) {
            if let progress = state.progress { ProgressView(value: progress) }
            HStack(alignment: .center, spacing: 10) {
                Text(model.status(engine)).textStyle(.detail, .secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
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


    // MARK: Recording

    private var details: some View {
        var rows: [(label: String, value: String)] = []
        if let recorded = recorded { rows.append(("Recorded", recorded)) }
        if let facts = model.facts {
            if let duration = facts.duration { rows.append(("Duration", clockTime(duration))) }
            if let trim = model.trim { rows.append(("Trimmed", trimRange(trim) + " (" + clockTime(trim.duration) + " kept)")) }
            if let rate = facts.frameRate { rows.append(("Frame rate", String(format: "%.0f Hz", rate))) }
            rows.append(("Size", ByteCountFormatter.string(fromByteCount: facts.bytes, countStyle: .file)))
            rows.append(("Orientation", facts.held == .portrait ? "Portrait" : "Landscape"))
        }
        if let quality = model.quality {
            if let locked = quality.focusLocked { rows.append(("Focus", locked ? "Locked" : "Automatic")) }
            rows.append(("Frames lost", "\(quality.framesLost)"))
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
    @State private var hidden: Set<Int> = []   // engines whose path is not laid over, by raw value
    /// Whether the map is shown filled in from the mesh (Guidance/DenseCloud.swift); only for display.
    @AppStorage("resultDenseCloud") private var showsDense = false
    /// Counts the taps on Center: each puts the map view back to its start.
    /// Share of the page's height the map takes, at least 240 points; the video's picture takes the same.
    static let heightShare: CGFloat = 0.46
    @State private var recentre = 0
    @State private var fullScreen = false
    /// Whether the full-screen map shows the video beside it.
    @AppStorage("resultFullScreenVideo") private var fullScreenVideo = false

    private var engine: ResultEngine { model.selected }
    private var state: ResultModel.State { model.state(model.selected) }
    /// The engines that have a path to draw, the one shown first.
    private var drawn: [ResultEngine] { model.engines.filter { model.tracks[$0] != nil } }

    /// The places on the path a tap can go to: indices into the path.
    private var picks: [Int] {
        guard state.summary != nil, let track = model.tracks[engine], video.player != nil else { return [] }
        return Array(stride(from: 0, to: track.t.count, by: max(1, track.t.count / 400)))
    }

    /// The map filled in from the mesh, if asked for and made for this result.
    private var filled: DenseCloud.Result? {
        showsDense ? model.dense[engine].flatMap { $0.revision == state.revision ? $0.cloud : nil } : nil
    }

    /// The map with the other paths, the mark of the video's moment and the taps that seek it.
    private func card(recentre: Int) -> some View {
        // The camera's mark follows the frame the video shows, as the points over the video do
        // (Guidance/VideoFrameClock.swift): only the mark's layers change with it.
        FrameClockReader(clock: video.frames) { shown in card(recentre: recentre, at: shown ?? video.time) }
    }

    private func card(recentre: Int, at videoTime: Double) -> MapCard {
        let track = model.tracks[engine]
        let others: [(path: [SIMD3<Float>], colour: UIColor)] = state.summary == nil ? [] : drawn.compactMap { other in
            guard other != engine, !hidden.contains(other.rawValue), let path = model.path(of: other, on: engine) else { return nil }
            return (path, other.colour)
        }
        // Where the camera was at the moment the video shows.
        var marker: SIMD3<Float>?, markerForward: SIMD3<Float>?
        let picks = self.picks
        if !picks.isEmpty, let track = track, let now = model.recordingTime(video: videoTime), let k = track.index(at: now, within: 0.5) {
            marker = SIMD3<Float>(track.p[k])
            let f = track.q[k].act(SIMD3<Double>(0, 0, 1))
            markerForward = SIMD3<Float>(Float(f.x), Float(f.y), Float(f.z))
        }
        let filled = self.filled
        var shot = state.summary?.shot
        if let filled = filled, !filled.points.isEmpty {
            shot?.points = filled.points
            shot?.colors = filled.colors
        }
        return MapCard(shot: shot, token: "\(engine.rawValue)-\(state.revision)-\(filled == nil ? "map" : "dense")", colour: engine.colour,
                       pointLimit: filled == nil ? nil : 10_000, recentre: recentre,
                       others: others, othersToken: "\(engine.rawValue)-\(others.count)-\(hidden.sorted())-\(model.tracks.count)",
                       marker: marker, markerForward: markerForward,
                       startForward: track?.q.first.map { q in let f = q.act(SIMD3<Double>(0, 0, 1)); return SIMD3<Float>(Float(f.x), Float(f.y), Float(f.z)) },
                       pickable: track.map { whole in picks.map { SIMD3<Float>(whole.p[$0]) } } ?? [],
                       onPick: { index in
                           guard let track = track, picks.indices.contains(index), let at = model.videoTime(recording: track.t[picks[index]]) else { return }
                           video.seek(to: at)
                       })
    }

    /// Center and full screen, over the map's top right corner.
    private func mapButtons(full: Bool) -> some View {
        HStack(spacing: 8) {
            if full && video.player != nil {
                Button { fullScreenVideo.toggle() } label: { Image(systemName: fullScreenVideo ? "play.rectangle.fill" : "play.rectangle") }
                    .accessibilityLabel(fullScreenVideo ? "Hide the video" : "Show the video beside the map")
            }
            Button { recentre += 1 } label: { Image(systemName: "scope") }
                .accessibilityLabel("Center the map")
            Button { fullScreen.toggle() } label: {
                Image(systemName: full ? "xmark" : "arrow.up.left.and.arrow.down.right")
            }
            .accessibilityLabel(full ? "Close the full screen map" : "Show the map full screen")
        }
        .buttonStyle(MapButtonStyle())
        .padding(8)
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            ZStack(alignment: .topTrailing) {
                Color.black
                // Without a result the map view is hidden: empty, it asks to move the phone, as on the recording screen.
                card(recentre: recentre)
                    .opacity(state.summary == nil ? 0 : 1)
                if state.summary != nil { mapButtons(full: false) }
                if state.summary == nil {
                    Group {
                        if state.progress != nil || !model.loaded {
                            ProgressView().controlSize(.large).tint(.white)
                        } else {
                            VStack(spacing: 8) {
                                Image(systemName: "point.topleft.down.curvedto.point.bottomright.up").textFont(.hero)
                                Text(state.failure == nil ? "No path and map yet" : "No result")
                            }
                            .textTone(.onDarkSecondary)
                        }
                    }
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                }
            }
            // Under half the screen, so the page can always be moved by what is below the map:
            // a finger on the map turns the map.
            .containerRelativeFrame(.vertical) { length, _ in max(240, length * Self.heightShare) }
            .clipShape(RoundedRectangle(cornerRadius: 14))
            if state.summary != nil {
                legend
                if canFill { denseSwitch }
                // How to move the map is for the tutorials (docs/tutorial_notes.md), not said here.
            }
        }
        .fullScreenCover(isPresented: $fullScreen) {
            // The same map, the whole screen large; its view starts afresh.
            // With the video: beside the map on a wide screen, under it on a tall one.
            GeometryReader { space in
                let wide = space.size.width > space.size.height
                let layout = wide ? AnyLayout(HStackLayout(spacing: 8)) : AnyLayout(VStackLayout(spacing: 8))
                layout {
                    ZStack(alignment: .topTrailing) {
                        Color.black
                        card(recentre: recentre)
                        mapButtons(full: true)
                    }
                    if fullScreenVideo && video.player != nil {
                        VideoCard(model: model, video: video, fills: true)
                    }
                }
            }
            .background(Color.black.ignoresSafeArea())
            .statusBarHidden()
        }
    }

    /// Whether this result's map can be filled in: a full result with points and its path.
    private var canFill: Bool { state.full && (state.summary?.shot.points.count ?? 0) >= 3 && model.tracks[engine] != nil }

    /// The switch between the map's own points and the map filled in from the mesh (points on the
    /// triangles between the measured ones, not measured; what they are is for the tutorials).
    private var denseSwitch: some View {
        Toggle("Dense points", isOn: $showsDense)
            .accessibilityHint("Fills the map in between its points; these are not measured")
            .task(id: "\(engine.rawValue)-\(state.revision)-\(model.tracks[engine] != nil)-\(model.frames != nil)-\(showsDense)") {
                if showsDense || engine == .own { model.densify(engine) }
            }
    }

    /// Which colour is whose. A tap takes another engine's path out of the map or puts it back.
    private var legend: some View {
        // One line where it fits, else the paths above the marks.
        ViewThatFits(in: .horizontal) {
            HStack(spacing: 12) { legendPaths; legendMarks; Spacer(minLength: 0) }
            VStack(alignment: .leading, spacing: 6) {
                HStack(spacing: 14) { legendPaths; Spacer(minLength: 0) }
                HStack(spacing: 14) { legendMarks; Spacer(minLength: 0) }
            }
        }
        .textFont(.caption)
        .textTone(.secondary)
        .lineLimit(1)
    }

    /// The paths drawn, one per engine; a tap takes another engine's path out of the map or puts it back.
    @ViewBuilder
    private var legendPaths: some View {
        if drawn.count > 1 {
            ForEach(drawn, id: \.self) { other in
                let off = other != engine && hidden.contains(other.rawValue)
                Button {
                    if other == engine { return }
                    if off { hidden.remove(other.rawValue) } else { hidden.insert(other.rawValue) }
                } label: {
                    HStack(spacing: 5) {
                        Capsule().fill(Color(other.colour)).frame(width: 14, height: 3)   // a path: a line, as on the map
                        Text(other.title).fontWeight(other == engine ? .semibold : .regular).strikethrough(off)
                    }
                    .opacity(off ? 0.45 : 1)
                }
                .buttonStyle(.plain)
                .accessibilityLabel(other == engine ? "\(other.title), shown" : off ? "Show the path of \(other.title)" : "Hide the path of \(other.title)")
            }
        }
    }

    /// What the marks on the path are, each drawn as on the map: the camera's frustum at the
    /// start (white) and the end (green), a dot where the video is.
    @ViewBuilder
    private var legendMarks: some View {
        legendCamera(.primary, filled: false, "Start")
        legendCamera(.green, filled: true, "End")
        if video.player != nil { legendCamera(.yellow, filled: true, "Video") }
    }

    /// A camera of the map, drawn as there (a frustum seen from the side and a little above), and its word.
    private func legendCamera(_ colour: Color, filled: Bool, _ word: String) -> some View {
        HStack(spacing: 4) {
            ZStack {
                if filled { FrustumIcon(plane: true).fill(colour.opacity(0.3)) }
                FrustumIcon().stroke(colour, style: StrokeStyle(lineWidth: 1.2, lineJoin: .round))
            }
            .frame(width: 17, height: 13)
            Text(word)
        }
        .accessibilityElement(children: .combine)
        .accessibilityLabel("Camera at \(word.lowercased())")
    }
}

/// The video card's shape from its picture's, or none when it fills the room it is given.
private struct CardShape: ViewModifier {
    let aspect: CGFloat?
    var heightShare: CGFloat? = nil
    func body(content: Content) -> some View {
        if let share = heightShare {
            content.containerRelativeFrame(.vertical) { length, _ in max(240, length * share) }
        } else if let aspect = aspect {
            content.aspectRatio(aspect, contentMode: .fit)
        } else {
            content
        }
    }
}

/// A small round button over the map.
private struct MapButtonStyle: ButtonStyle {
    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .font(.system(size: 15, weight: .semibold))
            .foregroundStyle(.white)
            .frame(width: 34, height: 34)
            .background(Circle().fill(Color.black.opacity(configuration.isPressed ? 0.75 : 0.5)))
            .overlay(Circle().stroke(Color.white.opacity(0.25), lineWidth: 1))
            .contentShape(Circle())
    }
}

/// The camera as the map draws it (MapView's frustum), small: the image plane seen from the
/// side, with lines to the tip. Also in the legend of the live map (MapView).
struct FrustumIcon: Shape {
    /// Only the image plane, to fill it.
    var plane = false

    /// The pyramid seen from the side and a little above: the tip on the left, the image plane on
    /// the right as a slanted four-sided face, its near edge lower and to the left of its far one.
    func path(in r: CGRect) -> Path {
        func at(_ x: CGFloat, _ y: CGFloat) -> CGPoint { CGPoint(x: r.minX + x * r.width, y: r.minY + y * r.height) }
        let tip = at(0, 0.55)
        let corners = [at(0.6, 0.22), at(1, 0.02), at(1, 0.74), at(0.6, 0.98)]
        var p = Path()
        p.addLines(corners)
        p.closeSubpath()
        if plane { return p }
        for c in corners { p.move(to: tip); p.addLine(to: c) }
        return p
    }
}

/// The map view of the recording screen (Guidance/MapView.swift), at full size.
private struct MapCard: UIViewRepresentable {
    let shot: LiveMapSnapshot?
    let token: String
    let colour: UIColor
    /// Points drawn at most, if more than the map view's own (the map filled in from the mesh).
    var pointLimit: Int? = nil
    /// Changed, the view goes back to its start (the Center button).
    var recentre = 0
    let others: [(path: [SIMD3<Float>], colour: UIColor)]
    let othersToken: String
    let marker: SIMD3<Float>?
    var markerForward: SIMD3<Float>? = nil
    var startForward: SIMD3<Float>? = nil
    let pickable: [SIMD3<Float>]
    let onPick: (Int) -> Void

    final class Coordinator {
        var token: String?
        var othersToken: String?
        var recentre: Int?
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
            map.pointLimit = pointLimit
            // From one engine to the next the view stays as the person turned it, to compare.
            if let shot = shot { map.show(shot) } else { map.reset() }
        }
        if context.coordinator.othersToken != othersToken {
            context.coordinator.othersToken = othersToken
            map.others = others
        }
        if context.coordinator.recentre != recentre {
            if context.coordinator.recentre != nil { map.resetView() }
            context.coordinator.recentre = recentre
        }
        map.pickable = pickable
        map.onPick = pickable.isEmpty ? nil : onPick
        if map.marker != marker { map.marker = marker }
        if map.markerForward != markerForward { map.markerForward = markerForward }
        if map.startForward != startForward { map.startForward = startForward }
    }
}

/// The recording's video, turned upright (Helpers/UprightVideo.swift), with the map's points
/// drawn where the camera saw them.
private struct VideoCard: View {
    @ObservedObject var model: ResultModel
    @ObservedObject var video: VideoLink
    @State private var aspect: CGFloat = 4.0 / 3.0
    @State private var missing = false
    /// Takes all the room it is given, the picture fitted into it (the full-screen map), instead of
    /// a height from the video's shape.
    var fills = false
    /// The picture as high as the map (this share of the page's height, at least 240 points), the
    /// video fitted into it (21 Dec 2026: map and video the same height).
    var heightShare: CGFloat? = nil

    var body: some View {
        ZStack {
            Color.black
            if let player = video.player {
                VideoPlayer(player: player)
                    .aspectRatio(aspect, contentMode: .fit)
                    .overlay {
                      FrameClockReader(clock: video.frames) { shown in
                        let places = seen(at: shown ?? video.time)
                        Canvas { context, size in
                            let at = places.map { CGPoint(x: $0.place.x * size.width, y: $0.place.y * size.height) }
                            for p in at {
                                let dot = CGRect(x: p.x - 2, y: p.y - 2, width: 4, height: 4)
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
        .frame(maxWidth: .infinity, maxHeight: fills ? .infinity : nil)
        .modifier(CardShape(aspect: fills || heightShare != nil ? nil : max(aspect, 0.85), heightShare: heightShare))   // a portrait video is not taller than the screen is wide
        .clipShape(RoundedRectangle(cornerRadius: 14))
        .task {
            // A second view of the same video (the full-screen map) plays the player there is.
            if video.player != nil {
                aspect = video.shown.width / max(video.shown.height, 1)
                return
            }
            // Right after a recording the file is still being closed: keeps looking for a while.
            let directory = model.directory
            for attempt in 0..<(model.afterRecording ? 40 : 1) {
                if attempt > 0 { try? await Task.sleep(for: .seconds(1)) }
                if Task.isCancelled { return }
                if let found = await UprightVideo.asset(of: directory) {
                    aspect = found.size.width / found.size.height
                    video.attach(found, held: UprightVideo.hold(of: directory))
                    video.readPictureTimes(directory)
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

    /// The points of the map shown, where the camera saw them in the frame the video shows
    /// (`videoTime`, s into the video):
    /// places in the upright picture, each from 0 to 1. The map's points are put through the
    /// camera's pose and focal length of that moment. Points behind a wall are drawn too: the
    /// map does not know what hides what.
    private func seen(at videoTime: Double) -> [(place: CGPoint, depth: Double)] {
        let engine = model.selected
        guard let points = model.state(engine).summary?.shot.points, !points.isEmpty,
              let track = model.tracks[engine], let frames = model.frames,
              let now = model.recordingTime(video: videoTime), let k = track.index(at: now, within: 0.1) else { return [] }
        let f = frames.index(at: now)
        let fx = frames.fx[f], fy = frames.fy[f], cx = frames.cx[f], cy = frames.cy[f]
        guard fx > 0, fy > 0 else { return [] }
        // Between two poses (our path has one for every second picture or so) the camera is put
        // where it was at that moment, the rotation and the place taken in between.
        var q = track.q[k], p = track.p[k]
        let j = track.t[k] <= now ? k + 1 : k - 1
        if track.t.indices.contains(j), abs(track.t[j] - track.t[k]) <= 0.1, track.t[j] != track.t[k] {
            let a = min(k, j), b = max(k, j), share = (now - track.t[a]) / (track.t[b] - track.t[a])
            if share >= 0 && share <= 1 {
                q = simd_slerp(track.q[a], track.q[b], share)
                p = track.p[a] + (track.p[b] - track.p[a]) * share
            }
        }
        let back = q.inverse
        let w = Double(video.sensor.width), h = Double(video.sensor.height)
        var out: [(place: CGPoint, depth: Double)] = []
        for index in stride(from: 0, to: points.count, by: max(1, points.count / 4000)) {
            let c = back.act(V3(points[index]) - p)
            if c.z < 0.05 { continue }
            let u = (fx * c.x / c.z + cx) / w, v = (fy * c.y / c.z + cy) / h
            if u < 0 || u > 1 || v < 0 || v > 1 { continue }
            switch video.held {
            case .landscape: out.append((CGPoint(x: u, y: v), c.z))
            case .landscapeFlipped: out.append((CGPoint(x: 1 - u, y: 1 - v), c.z))
            case .portrait: out.append((CGPoint(x: 1 - v, y: u), c.z))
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
