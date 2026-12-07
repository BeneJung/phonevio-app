//
//  ExperimentsView.swift
//  PhoneVIO
//
//  One page for trying other settings on a recording: the runs there are, side by side
//  (every path in one top view, the numbers in one table, the distance from the reference
//  over the recording), and under them the next run: a set of values to start from, the
//  values themselves, and the one button that computes. Opened with "Try other settings"
//  on a recording's page. Nothing here changes the standard result.
//
//  A run is kept in the recording's folder under phone_vio/runs/<time>/ (trajectory.txt,
//  summary.json, run.json with its name), so that the next one does not replace it. The
//  standard result, ORB-SLAM3's and ARKit's path are listed as they stand.
//
//  The reference every path is laid on is ARKit's, where the recording has it: turned and
//  moved to fit, the size left alone. ARKit is not the truth; where the person stood on the
//  marked spot again, "Back at the mark" is the number measured against the floor.
//

import Charts
import SwiftUI
import simd

// MARK: - Kept runs

enum RunStore {
    struct Kept: Identifiable, Equatable {
        let id: String      // the folder's name
        let folder: URL
        var name: String
    }

    static func folder(_ directory: URL) -> URL {
        directory.appendingPathComponent("phone_vio").appendingPathComponent("runs", isDirectory: true)
    }

    static func list(_ directory: URL) -> [Kept] {
        let names = (try? FileManager.default.contentsOfDirectory(atPath: folder(directory).path)) ?? []
        return names.sorted().compactMap { name in
            let url = folder(directory).appendingPathComponent(name, isDirectory: true)
            guard FileManager.default.fileExists(atPath: url.appendingPathComponent("trajectory.txt").path) else { return nil }
            var title = name
            if let data = try? Data(contentsOf: url.appendingPathComponent("run.json")),
               let info = try? JSONSerialization.jsonObject(with: data) as? [String: Any], let stored = info["name"] as? String { title = stored }
            return Kept(id: name, folder: url, name: title)
        }
    }

    /// Copies an engine's result as it is stored now into a folder of its own.
    @discardableResult
    static func keep(_ directory: URL, engine: ResultEngine, name: String) -> Kept? {
        let fm = FileManager.default
        let source = directory.appendingPathComponent("phone_vio")
        let stamp = DateFormatter()
        stamp.dateFormat = "yyyyMMdd-HHmmss"
        stamp.locale = Locale(identifier: "en_US_POSIX")
        var id = stamp.string(from: Date())
        var target = folder(directory).appendingPathComponent(id, isDirectory: true)
        var count = 1
        while fm.fileExists(atPath: target.path) {
            count += 1
            id = stamp.string(from: Date()) + "-\(count)"
            target = folder(directory).appendingPathComponent(id, isDirectory: true)
        }
        do {
            try fm.createDirectory(at: target, withIntermediateDirectories: true)
            try fm.copyItem(at: source.appendingPathComponent(engine.prefix + "trajectory.txt"), to: target.appendingPathComponent("trajectory.txt"))
            let summary = source.appendingPathComponent(engine.prefix + "summary.json")
            if fm.fileExists(atPath: summary.path) { try fm.copyItem(at: summary, to: target.appendingPathComponent("summary.json")) }
            let timing = source.appendingPathComponent(engine.prefix + "timing.json")
            if fm.fileExists(atPath: timing.path) { try? fm.copyItem(at: timing, to: target.appendingPathComponent("timing.json")) }
            let info: [String: Any] = ["name": name, "engine": engine.title, "kept": ISO8601DateFormatter().string(from: Date())]
            try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted]).write(to: target.appendingPathComponent("run.json"))
        } catch {
            try? fm.removeItem(at: target)
            return nil
        }
        return Kept(id: id, folder: target, name: name)
    }

    static func delete(_ run: Kept) { try? FileManager.default.removeItem(at: run.folder) }
}

// MARK: - What is compared

/// One path in the comparison, with everything the page shows of it.
struct CompareEntry: Identifiable {
    let id: String
    var name: String
    var detail = ""               // what was changed from the standard
    var colour: Color
    var kept: RunStore.Kept?      // set for a kept run: it can be deleted
    var isReference = false
    var top: [CGPoint] = []       // the path seen from above [m], laid on the reference
    var apart: [(t: Double, cm: Double)] = []   // distance from the reference over the recording
    var pathLength = 0.0
    var startToEnd = 0.0
    var back: Double?             // m from the start at the last return to the mark
    var fromReference: Double?    // m, root mean square, after laying it on the reference
    var size: Double?             // the factor that would bring it to the reference's size
    var located: Double?          // share of the frames located by the pictures
    var lost: Int?                // times the map was lost
    var loops: Int?               // places recognised
    var points: Int?
    var seconds: Double?          // time the computation took
}

private let runColours: [Color] = [.purple, .green, .pink, .mint, .indigo, .brown, .yellow, .red, .gray]

/// Reads everything there is to compare for one recording. Nothing is computed but the
/// laying of one path on another.
final class CompareModel: ObservableObject {
    let directory: URL
    @Published private(set) var entries: [CompareEntry] = []
    @Published private(set) var referenceName: String?
    @Published private(set) var loaded = false
    @Published var hidden: Set<String> = []
    private var generation = 0

    init(directory: URL) { self.directory = directory }

    func reload() {
        generation += 1
        let wanted = generation
        let directory = self.directory
        DispatchQueue.global(qos: .userInitiated).async {
            let (entries, reference) = CompareModel.read(directory)
            DispatchQueue.main.async {
                guard wanted == self.generation else { return }
                self.entries = entries
                self.referenceName = reference
                self.hidden.formIntersection(Set(entries.map { $0.id }))
                self.loaded = true
            }
        }
    }

    func delete(_ entry: CompareEntry) {
        guard let kept = entry.kept else { return }
        RunStore.delete(kept)
        entries.removeAll { $0.id == entry.id }
        reload()
    }

    private static func json(_ url: URL) -> [String: Any] {
        guard let data = try? Data(contentsOf: url), let read = try? JSONSerialization.jsonObject(with: data) as? [String: Any] else { return [:] }
        return read
    }

    /// The detail of a stored ORB-SLAM3 result: "ORB-SLAM3 (older port)" if an earlier version of the
    /// port computed it (`MethodNames.orbSlamShown`); empty for the plain port.
    private static func orbSlamDetail(_ info: [String: Any]) -> String {
        if info.isEmpty { return "" }   // no summary file: nothing to tell
        let name = MethodNames.orbSlamShown(info)
        return name == MethodNames.orbSlam ? "" : name
    }

    private static func read(_ directory: URL) -> ([CompareEntry], String?) {
        struct Raw {
            var entry: CompareEntry
            var track: PathTrack
            var info: [String: Any]
        }
        let folder = directory.appendingPathComponent("phone_vio")
        var raws: [Raw] = []
        if let track = PathTrack(directory: directory, engine: .arkit) {
            raws.append(Raw(entry: CompareEntry(id: "arkit", name: "ARKit", detail: "as recorded", colour: Color(ResultEngine.arkit.colour), isReference: true),
                            track: track, info: [:]))
        }
        for engine in [ResultEngine.own, .orbSlam3] {
            guard let track = PathTrack(directory: directory, engine: engine) else { continue }
            let info = json(folder.appendingPathComponent(engine.prefix + "summary.json"))
            raws.append(Raw(entry: CompareEntry(id: engine.prefix + "result", name: engine == .own ? "Standard" : engine.title,
                                                detail: engine == .own ? (info["arkit_assisted"] != nil ? "\(MethodNames.own), ARKit-assisted" : MethodNames.own)
                                                    : Self.orbSlamDetail(info),
                                                colour: Color(engine.colour)),
                            track: track, info: info))
        }
        for (index, kept) in RunStore.list(directory).enumerated() {
            guard let track = PathTrack(trajectory: kept.folder.appendingPathComponent("trajectory.txt")) else { continue }
            let info = json(kept.folder.appendingPathComponent("summary.json"))
            let changed = (info["settings_changed"] as? [String] ?? []).joined(separator: ", ")
            raws.append(Raw(entry: CompareEntry(id: kept.id, name: kept.name, detail: changed, colour: runColours[index % runColours.count], kept: kept),
                            track: track, info: info))
        }
        guard !raws.isEmpty else { return ([], nil) }
        if !raws.contains(where: { $0.entry.isReference }) { raws[0].entry.isReference = true }
        let reference = raws.first { $0.entry.isReference }!
        // Seen from above: against gravity. ARKit's world has y up; ours stores its own.
        var up = V3(0, 1, 0)
        if reference.entry.id != "arkit" {
            up = V3(0, 0, 1)
            if let stored = reference.info["up"] as? [NSNumber], stored.count == 3 {
                up = simd_normalize(V3(stored[0].doubleValue, stored[1].doubleValue, stored[2].doubleValue))
            }
        }
        let other = abs(up.x) < 0.9 ? V3(1, 0, 0) : V3(0, 1, 0)
        let e1 = simd_normalize(simd_cross(up, other)), e2 = simd_cross(up, e1)
        let marks = readNumberTable(directory.appendingPathComponent("marks.csv"))["timestamp"]?.filter { $0.isFinite } ?? []
        let ref = reference.track
        var out: [CompareEntry] = []
        for raw in raws {
            var entry = raw.entry
            let track = raw.track
            for k in 1..<track.p.count { entry.pathLength += simd_length(track.p[k] - track.p[k - 1]) }
            entry.startToEnd = simd_length(track.p[track.p.count - 1] - track.p[0])
            if marks.count >= 2, let start = track.index(at: marks[0], within: 1.0),
               let last = marks.dropFirst().compactMap({ track.index(at: $0, within: 0.5) }).last, last > start {
                entry.back = simd_length(track.p[last] - track.p[start])
            }
            // Laid on the reference where the two have poses at the same times.
            var fit = Similarity()
            if !entry.isReference {
                var from: [V3] = [], to: [V3] = [], times: [Double] = []
                var j = 0
                for i in stride(from: 0, to: track.t.count, by: max(1, track.t.count / 1500)) {
                    while j + 1 < ref.t.count && abs(ref.t[j + 1] - track.t[i]) <= abs(ref.t[j] - track.t[i]) { j += 1 }
                    if abs(ref.t[j] - track.t[i]) < 0.05 { from.append(track.p[i]); to.append(ref.p[j]); times.append(track.t[i]) }
                }
                if from.count >= 10, let rigid = fitSimilarity(from, to: to, withScale: false) {
                    fit = rigid
                    var sum = 0.0
                    let every = max(1, from.count / 300)
                    for k in 0..<from.count {
                        let d = simd_length(rigid.apply(from[k]) - to[k])
                        sum += d * d
                        if k % every == 0 { entry.apart.append((times[k] - ref.t[0], 100 * d)) }
                    }
                    entry.fromReference = (sum / Double(from.count)).squareRoot()
                    entry.size = fitSimilarity(from, to: to, withScale: true)?.scale
                }
            }
            let every = max(1, track.p.count / 1500)
            entry.top = stride(from: 0, to: track.p.count, by: every).map { k -> CGPoint in
                let x = fit.apply(track.p[k])
                return CGPoint(x: simd_dot(x, e1), y: simd_dot(x, e2))
            }
            func number(_ key: String) -> Double? { (raw.info[key] as? NSNumber)?.doubleValue }
            entry.located = number("located_share") ?? (number("located").flatMap { a in number("frames").map { a / max($0, 1) } })
            if let maps = number("maps"), entry.id != ResultEngine.orbSlam3.prefix + "result" { entry.lost = max(Int(maps) - 1, 0) }
            if (raw.info["loop_closing"] as? NSNumber)?.boolValue == true { entry.loops = number("loops").map { Int($0) } }
            entry.points = number("points").map { Int($0) }
            entry.seconds = number("total_s")
            out.append(entry)
        }
        return (out, reference.entry.name)
    }
}

// MARK: - The page

struct ExperimentsView: View {
    @ObservedObject var model: ResultModel
    @StateObject private var compare: CompareModel
    let onDone: () -> Void
    @State private var showingValues = false
    @State private var showingChart = false
    @State private var deleting: CompareEntry?
    @State private var looking: CompareEntry?
    @State private var replaced: String?
    @State private var looked = 0   // counted up when the values may have changed

    init(model: ResultModel, onDone: @escaping () -> Void) {
        self.model = model
        _compare = StateObject(wrappedValue: CompareModel(directory: model.directory))
        self.onDone = onDone
    }

    private var run: ResultModel.State { model.state(.variant) }
    private var busy: Bool { run.progress != nil || run.waiting }
    private var shown: [CompareEntry] { compare.entries.filter { !compare.hidden.contains($0.id) } }
    private var hasDepth: Bool { model.facts?.depth ?? false }
    /// Depth that the LiDAR term of the whole fit can use: it needs ARKit's confidence pictures
    /// beside the depth, which a recording made with the camera alone does not have (5 Dec 2026).
    private var hasLidarDepth: Bool { hasDepth && (model.facts?.confidence ?? false) }
    private var hasArkit: Bool { compare.entries.contains { $0.id == "arkit" } }

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 18) {
                section("Next run") { next }
                if busy || run.failure != nil { running }
                if !compare.loaded {
                    ProgressView().frame(maxWidth: .infinity).padding(.top, 30)
                } else if compare.entries.isEmpty {
                    empty
                } else {
                    section("Runs") {
                        TopView(entries: shown)
                            .frame(height: 300)
                            .clipShape(RoundedRectangle(cornerRadius: 14))
                        if let reference = compare.referenceName, compare.entries.count > 1 {
                            Text("Seen from above. Every path is turned and moved to fit \(reference == "ARKit" ? "ARKit's" : "the first"), its size left as it is. Pinch to zoom, tap twice to see all.")
                                .font(.footnote).foregroundStyle(.secondary)
                        }
                        legend
                    }
                    section("Numbers") {
                        NumbersTable(entries: shown, reference: compare.referenceName ?? "")
                        Text("Green: the best of a row where less is better. \"Size against\" is how much larger (+) or smaller (-) the path is than the reference.")
                            .font(.footnote).foregroundStyle(.secondary)
                    }
                    if shown.contains(where: { !$0.apart.isEmpty }) {
                        DisclosureGroup(isExpanded: $showingChart) {
                            apartChart.padding(.top, 6)
                        } label: {
                            Text("Distance from \(compare.referenceName ?? "the reference") over the recording").font(.headline).foregroundStyle(Color.primary)
                        }
                    }
                }
                // A recording made with the camera alone has no ARKit path: the first path is the reference there.
                Text(model.hasArkitPath
                     ? "ARKit's path is what the others are laid on, not the truth: it uses the same camera and motion sensors and moves its path at once when it recognises a place. If you stood on the marked spot again, \"Back at the mark\" is measured against the floor alone."
                     : "Recorded without ARKit, so there is no ARKit path: the first path is what the others are laid on, not the truth. If you stood on the marked spot again, \"Back at the mark\" is measured against the floor alone.")
                    .font(.footnote).foregroundStyle(.secondary)
            }
            .padding(16)
        }
        .background(Color("BackgroundColor").ignoresSafeArea())
        .navigationTitle("Experiments")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done", action: onDone) } }
        .onAppear { compare.reload() }
        .onChange(of: model.runsKept) { _, _ in compare.reload() }
        .onChange(of: model.tracks.count) { _, _ in compare.reload() }
        // Closing the values never computes: the run starts from its button here.
        .sheet(isPresented: $showingValues, onDismiss: {
            model.settingsChanged()
            looked += 1
        }) {
            NavigationStack { AdvancedSettingsView(onDone: { showingValues = false }, hasDepth: hasLidarDepth, hasArkit: hasArkit) }
        }
        .sheet(item: $looking) { entry in
            NavigationStack { RunDetail(directory: model.directory, entry: entry, others: compare.entries, quality: model.quality, onDone: { looking = nil }) }
        }
        .confirmationDialog("Delete this run?", isPresented: Binding(get: { deleting != nil }, set: { if !$0 { deleting = nil } }), titleVisibility: .visible) {
            Button("Delete", role: .destructive) {
                if let entry = deleting { compare.delete(entry) }
                deleting = nil
            }
        } message: {
            Text("Its path and numbers are removed from this phone. The recording and the other runs stay.")
        }
    }

    private func section<Content: View>(_ title: String, @ViewBuilder _ content: () -> Content) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            Text(title).font(.headline)
            content()
        }
    }

    private var empty: some View {
        VStack(spacing: 8) {
            Image(systemName: "point.topleft.down.curvedto.point.bottomright.up").font(.largeTitle)
            Text("Nothing to compare yet").font(.headline)
            Text("Compute the result on the recording's page, or a run above.")
                .font(.subheadline).multilineTextAlignment(.center)
        }
        .foregroundStyle(.secondary)
        .frame(maxWidth: .infinity)
        .padding(.vertical, 30)
    }

    // MARK: The next run

    /// What the next run will be computed with, and the button that computes it. A set of
    /// values to start from replaces what is changed, and says so.
    private var next: some View {
        let changed = Tuning.changed
        let active = Tuning.activePreset
        return VStack(alignment: .leading, spacing: 0) {
            Menu {
                ForEach(Tuning.presets, id: \.name) { preset in
                    let possible = !(preset.needsDepth && !hasLidarDepth) && !(preset.needsArkit && !hasArkit)
                    Button {
                        let before = Tuning.changed.count
                        Tuning.use(preset)
                        replaced = before > 0 && active?.name != preset.name ? "Replaced the \(before) value\(before == 1 ? "" : "s") changed before." : nil
                        model.settingsChanged()
                        looked += 1
                    } label: {
                        if active?.name == preset.name { Label(preset.name, systemImage: "checkmark") }
                        else if !possible {
                            Text(preset.name + (!preset.needsDepth ? " (needs a recording made with ARKit)"
                                                : hasDepth ? " (needs LiDAR depth recorded with ARKit)" : " (needs LiDAR depth)"))
                        }
                        else { Text(preset.name) }
                    }
                    .disabled(!possible)
                }
                if !changed.isEmpty {
                    Divider()
                    Button(role: .destructive) {
                        Tuning.reset()
                        replaced = nil
                        model.settingsChanged()
                        looked += 1
                    } label: { Label("Back to the standard values", systemImage: "arrow.uturn.backward") }
                }
            } label: {
                line("Start from", active?.name ?? (changed.isEmpty ? "Choose a set" : "Own choice"), symbol: "chevron.up.chevron.down")
            }
            .buttonStyle(.plain)
            .disabled(busy)
            Divider()
            Button { showingValues = true } label: {
                line("Values of the pipeline", changed.isEmpty ? "all standard" : "\(changed.count) changed", symbol: "chevron.right")
            }
            .buttonStyle(.plain)
            .disabled(busy)
            Divider()
            VStack(alignment: .leading, spacing: 8) {
                if changed.isEmpty {
                    Text("Nothing is changed yet. Choose a set to start from, or change single values.")
                        .font(.footnote).foregroundStyle(.secondary)
                } else {
                    Text((active.map { $0.note + " " } ?? "") + "Changed: " + Tuning.changedText.joined(separator: ", ") + ".")
                        .font(.footnote).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
                    if let replaced = replaced { Text(replaced).font(.footnote).foregroundStyle(.secondary) }
                    ForEach(changed.compactMap { item in Tuning.isActive(item) ? item.warn(Tuning.value(item)) : nil }, id: \.self) { WarningLabel($0) }
                    ForEach(changed.filter { !Tuning.isActive($0) }) { item in
                        WarningLabel("\"\(item.title)\" does nothing here: it needs \"\(item.needs.flatMap { Tuning.item($0)?.title } ?? "")\".")
                    }
                }
                Button { start() } label: {
                    Label(busy ? "Computing…" : "Run with these values", systemImage: "play.fill")
                        .font(.subheadline.weight(.semibold)).frame(maxWidth: .infinity, minHeight: 30)
                }
                .buttonStyle(.borderedProminent)
                .disabled(busy || changed.isEmpty || !model.loaded)
            }
            .padding(.vertical, 10)
        }
        .padding(.horizontal, 12)
        .background(Color.primary.opacity(0.06), in: RoundedRectangle(cornerRadius: 10))
        .id(looked)
    }

    private func line(_ title: String, _ value: String, symbol: String) -> some View {
        HStack(spacing: 8) {
            Text(title).font(.subheadline)
            Spacer(minLength: 8)
            Text(value).font(.subheadline).foregroundStyle(.secondary).lineLimit(1)
            Image(systemName: symbol).font(.footnote).foregroundStyle(.tertiary)
        }
        .frame(minHeight: 44)
        .contentShape(Rectangle())
    }

    private func start() {
        model.pendingRunName = Tuning.activePreset?.name ?? Tuning.changedText.joined(separator: ", ")
        model.compute(.variant)
    }

    // MARK: The runs

    /// Which colour is whose. A tap opens the run; the eye takes its path out of the picture
    /// and the table; a long press on a kept run deletes it.
    private var legend: some View {
        LazyVGrid(columns: [GridItem(.adaptive(minimum: 150), spacing: 8, alignment: .leading)], alignment: .leading, spacing: 8) {
            ForEach(compare.entries) { entry in
                let off = compare.hidden.contains(entry.id)
                HStack(spacing: 4) {
                    Button { looking = entry } label: {
                        HStack(spacing: 8) {
                            Circle().fill(entry.colour).frame(width: 11, height: 11)
                            VStack(alignment: .leading, spacing: 1) {
                                Text(entry.name).font(.subheadline.weight(.semibold)).lineLimit(2).minimumScaleFactor(0.85)
                                if !entry.detail.isEmpty { Text(entry.detail).font(.caption2).foregroundStyle(.secondary).lineLimit(1) }
                            }
                            Spacer(minLength: 0)
                        }
                        .frame(maxWidth: .infinity, minHeight: 44, alignment: .leading)
                        .contentShape(Rectangle())
                    }
                    .buttonStyle(.plain)
                    .accessibilityHint(entry.kept == nil ? "Opens its details" : "Opens its details. Touch and hold to delete.")
                    Button {
                        if off { compare.hidden.remove(entry.id) } else { compare.hidden.insert(entry.id) }
                    } label: {
                        Image(systemName: off ? "eye.slash" : "eye").font(.footnote).foregroundStyle(.secondary).frame(width: 34, height: 44)
                    }
                    .buttonStyle(.plain)
                    .accessibilityLabel(off ? "Show \(entry.name)" : "Hide \(entry.name)")
                }
                .padding(.leading, 10)
                .background(Color.primary.opacity(0.06), in: RoundedRectangle(cornerRadius: 10))
                .opacity(off ? 0.5 : 1)
                .contextMenu {
                    if entry.kept != nil {
                        Button(role: .destructive) { deleting = entry } label: { Label("Delete this run", systemImage: "trash") }
                    }
                }
            }
        }
    }

    private var running: some View {
        VStack(alignment: .leading, spacing: 8) {
            if let progress = run.progress { ProgressView(value: progress) }
            HStack(alignment: .firstTextBaseline) {
                Text(run.failure.map { "Not computed: \($0)." }
                     ?? (run.waiting ? "Waiting for the other computation to finish."
                                     : String(format: "Computing \"%@\": %.0f %%.", model.pendingRunName ?? "the run", 100 * (run.progress ?? 0))))
                    .font(.footnote).foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
                if busy { Button("Stop") { model.cancel() }.buttonStyle(.bordered).controlSize(.small) }
            }
        }
        .card()
    }

    private var apartChart: some View {
        Chart {
            ForEach(shown.filter { !$0.apart.isEmpty }) { entry in
                ForEach(Array(entry.apart.enumerated()), id: \.offset) { _, sample in
                    LineMark(x: .value("Time", sample.t), y: .value("Distance", sample.cm), series: .value("Run", entry.id))
                        .foregroundStyle(entry.colour)
                        .lineStyle(StrokeStyle(lineWidth: 1.5))
                }
            }
        }
        .chartXAxisLabel("s into the recording")
        .chartYAxisLabel("cm")
        .frame(height: 190)
        .card()
        .accessibilityLabel("Distance of each path from the reference over the recording")
    }
}

// MARK: - One run

/// One run by itself: its path beside the standard's and the reference's, the verdict on
/// it, its numbers and everything else that is stored with it.
private struct RunDetail: View {
    let directory: URL
    let entry: CompareEntry
    let others: [CompareEntry]
    let quality: RecordingQuality?
    let onDone: () -> Void
    @State private var summary: MapSummary?
    @State private var read = false

    var body: some View {
        let beside = others.filter { $0.id == entry.id || $0.isReference || $0.id == ResultEngine.own.prefix + "result" }
        return ScrollView {
            VStack(alignment: .leading, spacing: 14) {
                if let summary = summary { VerdictView(summary: summary, quality: quality) }
                TopView(entries: beside)
                    .frame(height: 300)
                    .clipShape(RoundedRectangle(cornerRadius: 14))
                HStack(spacing: 12) {
                    ForEach(beside) { other in
                        HStack(spacing: 5) {
                            Circle().fill(other.colour).frame(width: 9, height: 9)
                            Text(other.id == entry.id ? "this run" : other.name).fontWeight(other.id == entry.id ? .semibold : .regular)
                        }
                    }
                    Spacer(minLength: 0)
                }
                .font(.caption).lineLimit(1).minimumScaleFactor(0.7)
                if let summary = summary {
                    ResultTiles(summary: summary)
                    PageHeading("Details")
                    ResultDetails(sections: summary.sections)
                } else if read {
                    Text("Only the path of this run is stored.").font(.footnote).foregroundStyle(.secondary)
                } else {
                    ProgressView().frame(maxWidth: .infinity)
                }
            }
            .padding(16)
        }
        .background(Color("BackgroundColor").ignoresSafeArea())
        .navigationTitle(entry.name)
        .navigationBarTitleDisplayMode(.inline)
        .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done", action: onDone) } }
        .onAppear {
            let directory = self.directory, entry = self.entry
            DispatchQueue.global(qos: .userInitiated).async {
                let found: MapSummary?
                if let kept = entry.kept {
                    found = storedSummary(directory, engine: .variant, prefix: "runs/\(kept.id)/")
                } else if entry.id == "arkit" {
                    found = storedSummary(directory, engine: .arkit)
                } else {
                    found = storedSummary(directory, engine: entry.id.hasPrefix(ResultEngine.orbSlam3.prefix) && !ResultEngine.orbSlam3.prefix.isEmpty ? .orbSlam3 : .own)
                }
                DispatchQueue.main.async { summary = found; read = true }
            }
        }
    }
}

// MARK: - The numbers

/// One column per path, one row per number; the best of a row where less is better is marked.
private struct NumbersTable: View {
    let entries: [CompareEntry]
    let reference: String

    private struct Line: Identifiable {
        let id: String
        let text: (CompareEntry) -> String
        var value: ((CompareEntry) -> Double?)?   // set where less is better
    }

    private var lines: [Line] {
        var out: [Line] = [
            Line(id: "Path", text: { String(format: "%.2f m", $0.pathLength) }),
            Line(id: "Start to end", text: { String(format: "%.2f m", $0.startToEnd) }),
        ]
        if entries.contains(where: { $0.back != nil }) {
            out.append(Line(id: "Back at the mark", text: { $0.back.map { String(format: "%.2f m off", $0) } ?? "–" }, value: { $0.back }))
        }
        if entries.contains(where: { $0.fromReference != nil }) {
            out.append(Line(id: "From \(reference)", text: { $0.isReference ? "reference" : $0.fromReference.map { String(format: "%.1f cm", 100 * $0) } ?? "–" },
                            value: { $0.fromReference }))
            out.append(Line(id: "Size against \(reference)", text: { $0.isReference ? "reference" : $0.size.map { String(format: "%+.1f %%", 100 * (1 / $0 - 1)) } ?? "–" },
                            value: { $0.size.map { abs(1 / $0 - 1) } }))
        }
        out.append(Line(id: "Located by the pictures", text: { $0.located.map { $0 < 0 ? "–" : String(format: "%.0f %%", 100 * $0) } ?? "–" }))
        out.append(Line(id: "Map lost", text: { $0.lost.map { $0 == 1 ? "once" : "\($0) times" } ?? "–" }))
        if entries.contains(where: { $0.loops != nil }) {
            out.append(Line(id: "Places seen again", text: { $0.loops.map { "\($0)" } ?? "–" }))
        }
        out.append(Line(id: "Map points", text: { $0.points.map { $0.formatted() } ?? "–" }))
        out.append(Line(id: "Computed in", text: { $0.seconds.map { $0 > 0 ? String(format: "%.0f s", $0) : "–" } ?? "–" }))
        return out
    }

    var body: some View {
        let lines = self.lines
        let rowHeight: CGFloat = 34, headHeight: CGFloat = 40
        return HStack(alignment: .top, spacing: 0) {
            VStack(alignment: .leading, spacing: 0) {
                Color.clear.frame(height: headHeight)
                ForEach(lines) { line in
                    Divider()
                    Text(line.id).font(.footnote).foregroundStyle(.secondary).lineLimit(2).minimumScaleFactor(0.8)
                        .frame(height: rowHeight, alignment: .leading)
                }
            }
            .frame(width: 104, alignment: .leading)
            ScrollView(.horizontal, showsIndicators: false) {
                HStack(alignment: .top, spacing: 0) {
                    ForEach(entries) { entry in
                        VStack(alignment: .trailing, spacing: 0) {
                            HStack(spacing: 5) {
                                Circle().fill(entry.colour).frame(width: 8, height: 8)
                                Text(entry.name).font(.caption.weight(.semibold)).lineLimit(2).multilineTextAlignment(.trailing)
                            }
                            .frame(height: headHeight, alignment: .trailing)
                            ForEach(lines) { line in
                                Divider()
                                Text(line.text(entry))
                                    .font(.footnote).monospacedDigit()
                                    .fontWeight(best(line) == entry.id ? .bold : .regular)
                                    .foregroundStyle(best(line) == entry.id ? Color.green : Color.primary)
                                    .frame(height: rowHeight, alignment: .trailing)
                            }
                        }
                        .frame(width: 84, alignment: .trailing)
                        .padding(.leading, 6)
                        .accessibilityElement(children: .combine)
                    }
                }
            }
        }
        .padding(12)
        .background(Color.primary.opacity(0.06), in: RoundedRectangle(cornerRadius: 10))
    }

    /// The path with the smallest value of a row, if the row has one to rank by and two to choose from.
    private func best(_ line: Line) -> String? {
        guard let value = line.value else { return nil }
        let ranked = entries.compactMap { entry -> (String, Double)? in
            if entry.isReference { return nil }
            return value(entry).map { (entry.id, $0) }
        }
        guard ranked.count >= 2 else { return nil }
        return ranked.min { $0.1 < $1.1 }?.0
    }
}

// MARK: - The paths from above

private struct TopView: View {
    let entries: [CompareEntry]
    @State private var zoom: CGFloat = 1
    @State private var pinch: CGFloat = 1
    @State private var offset = CGSize.zero
    @State private var drag = CGSize.zero

    var body: some View {
        Canvas { context, size in
            let all = entries.flatMap { $0.top }
            guard let first = all.first else { return }
            var lowX = first.x, highX = first.x, lowY = first.y, highY = first.y
            for p in all { lowX = min(lowX, p.x); highX = max(highX, p.x); lowY = min(lowY, p.y); highY = max(highY, p.y) }
            let spanX = max(highX - lowX, 0.2), spanY = max(highY - lowY, 0.2)
            let fitScale = min((size.width - 40) / spanX, (size.height - 40) / spanY)
            let scale = fitScale * zoom * pinch
            let centre = CGPoint(x: (lowX + highX) / 2, y: (lowY + highY) / 2)
            let shift = CGSize(width: offset.width + drag.width, height: offset.height + drag.height)
            func place(_ p: CGPoint) -> CGPoint {
                CGPoint(x: size.width / 2 + (p.x - centre.x) * scale + shift.width, y: size.height / 2 + (p.y - centre.y) * scale + shift.height)
            }
            // The reference under the others, the rest in the order of the list.
            for entry in entries.sorted(by: { $0.isReference && !$1.isReference }) where entry.top.count >= 2 {
                var path = Path()
                path.move(to: place(entry.top[0]))
                for p in entry.top.dropFirst() { path.addLine(to: place(p)) }
                context.stroke(path, with: .color(entry.colour),
                               style: StrokeStyle(lineWidth: entry.isReference ? 3.5 : 2, lineCap: .round, lineJoin: .round))
                let start = place(entry.top[0]), end = place(entry.top[entry.top.count - 1])
                context.fill(Path(ellipseIn: CGRect(x: start.x - 4, y: start.y - 4, width: 8, height: 8)), with: .color(entry.colour))
                context.stroke(Path(ellipseIn: CGRect(x: start.x - 4, y: start.y - 4, width: 8, height: 8)), with: .color(.white), lineWidth: 1)
                context.fill(Path(CGRect(x: end.x - 4, y: end.y - 4, width: 8, height: 8)), with: .color(entry.colour))
                context.stroke(Path(CGRect(x: end.x - 4, y: end.y - 4, width: 8, height: 8)), with: .color(.white), lineWidth: 1)
            }
            // A bar of a round length, about a quarter of the width.
            let target = Double(size.width) / 4 / Double(scale)
            let power = pow(10, floor(log10(target)))
            let length = [5.0, 2.0, 1.0].map { $0 * power }.first { $0 <= target } ?? power
            let px = CGFloat(length) * scale
            var bar = Path()
            bar.move(to: CGPoint(x: size.width - 12 - px, y: size.height - 12))
            bar.addLine(to: CGPoint(x: size.width - 12, y: size.height - 12))
            context.stroke(bar, with: .color(.white), lineWidth: 2)
            let label = length >= 1 ? String(format: "%g m", length) : String(format: "%g cm", length * 100)
            context.draw(Text(label).font(.caption2).foregroundColor(.white), at: CGPoint(x: size.width - 12, y: size.height - 24), anchor: .trailing)
            context.draw(Text("● start   ■ end").font(.caption2).foregroundColor(.white.opacity(0.8)), at: CGPoint(x: 12, y: size.height - 14), anchor: .leading)
        }
        .background(Color.black)
        .contentShape(Rectangle())
        .gesture(
            MagnificationGesture()
                .onChanged { pinch = $0 }
                .onEnded { zoom = min(max(zoom * $0, 1), 40); pinch = 1; if zoom == 1 { offset = .zero } }
        )
        // Moved with a finger only while zoomed in: otherwise a finger on the picture moves the page.
        .simultaneousGesture(
            DragGesture(minimumDistance: 8)
                .onChanged { drag = $0.translation }
                .onEnded { offset.width += $0.translation.width; offset.height += $0.translation.height; drag = .zero },
            including: zoom > 1 ? .all : .none
        )
        .onTapGesture(count: 2) { withAnimation { zoom = 1; offset = .zero } }
        .accessibilityLabel("The paths of \(entries.count) results seen from above")
    }
}
