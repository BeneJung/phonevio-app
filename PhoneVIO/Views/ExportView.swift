//
//  ExportView.swift
//  PhoneVIO
//
//  One page for everything that leaves the phone: what to include (the phone's result,
//  the recording itself or both), the format of the path, and under "Advanced" the choices
//  few people need. The files are written by ResultExport.swift, packed into a zip and
//  handed to the system's share sheet.
//
//  A trimmed recording (Odometry/RecordingTrim.swift) is exported as its stretch unless
//  "Original" is chosen: the stretch's files, its video included, are made for the export in the
//  temporary folder and removed once the share sheet has closed (16 Dec 2026).
//

import SwiftUI
import UIKit

struct ExportView: View {
    enum Content: String, CaseIterable, Identifiable {
        case result = "Result"
        case recording = "Recording"
        case both = "Everything"
        var id: String { rawValue }
    }

    let directory: URL
    var startAdvanced = false
    /// Opens the trim editor (the recording's page); nil where there is none.
    var onEditTrim: (() -> Void)? = nil
    let onClose: () -> Void

    @State private var content = Content.result
    @State private var pathFormat = TrajectoryFormat.tum
    @State private var zUp = true
    @State private var otherPathFormats = false
    @State private var mapPCD = false
    @State private var mapXYZ = false
    @State private var withPreview = false
    @State private var advanced = false
    @State private var working = false
    @State private var failure: String?
    @State private var archive: URL?
    @State private var stored: (full: Bool, preview: Bool, orbSlam3: Bool) = (false, false, false)
    @State private var recordingBytes: Int64 = 0
    @State private var trim: RecordingTrim?
    @State private var original = false
    @State private var wholeDuration = 0.0
    @State private var firstFrame = 0.0     // s, the time of the recording's first frame

    private var hasResult: Bool { stored.full || stored.preview || stored.orbSlam3 }
    private var includesResult: Bool { content != .recording && hasResult }

    var body: some View {
        NavigationView {
            Form {
                if trim != nil || onEditTrim != nil {
                    Section(header: Text("Version"), footer: Text(versionFooter)) {
                        if trim != nil {
                            Picker("Version", selection: $original) {
                                Text("Trimmed").tag(false)
                                Text("Original").tag(true)
                            }
                            .pickerStyle(SegmentedPickerStyle())
                        }
                        if let edit = onEditTrim {
                            Button(action: edit) {
                                Label(trim == nil ? "Trim recording" : "Edit trim", systemImage: "scissors")
                            }
                        }
                    }
                }
                Section(header: Text("What"), footer: Text(whatFooter)) {
                    Picker("What", selection: $content) {
                        ForEach(Content.allCases) { Text($0.rawValue).tag($0) }
                    }
                    .pickerStyle(SegmentedPickerStyle())
                    .disabled(!hasResult)
                }
                if includesResult {
                    Section(header: Text("Format of the path"), footer: Text(pathFormat.detail)) {
                        Picker("Format", selection: $pathFormat) {
                            ForEach(TrajectoryFormat.allCases, id: \.self) { Text($0.title).tag($0) }
                        }
                        .pickerStyle(SegmentedPickerStyle())
                    }
                    Section(footer: Text("The map is a point cloud in PLY, in metres, coloured where the colour is known.")) {
                        DisclosureGroup("Advanced", isExpanded: $advanced) {
                            Toggle("Z axis up", isOn: $zUp)
                            Text(zUp ? "The world has z against gravity, x along the first viewing direction, and starts at the first pose."
                                     : "The world is the first camera frame, as computed: x right, y down, z forward. Gravity is not along an axis.")
                                .textStyle(.detail, .secondary)
                            Toggle("Path in the other formats too", isOn: $otherPathFormats)
                            Toggle("Map also as PCD", isOn: $mapPCD)
                            Toggle("Map also as XYZ text", isOn: $mapXYZ)
                            if stored.full && stored.preview {
                                Toggle("Include the live preview's result", isOn: $withPreview)
                            }
                        }
                    }
                }
                Section {
                    Button(action: export) {
                        HStack {
                            if working { ProgressView().padding(.trailing, 6) }
                            Text(working ? "Preparing ..." : "Export")
                                .fontWeight(.semibold)
                        }
                        .frame(maxWidth: .infinity)
                    }
                    .disabled(working)
                }
            }
            .navigationBarTitle("Export", displayMode: .inline)
            .navigationBarItems(trailing: Button("Done", action: onClose))
        }
        .navigationViewStyle(StackNavigationViewStyle())
        .onAppear(perform: look)
        .onChange(of: original) { _, _ in lookAtResults() }
        .sheet(isPresented: Binding(get: { archive != nil }, set: { if !$0 { cleanUp() } })) {
            if let url = archive {
                ShareSheet(activityItems: [url]) { _, _, _, _ in
                    DispatchQueue.main.async { cleanUp() }
                }
            }
        }
        .alert(isPresented: Binding(get: { failure != nil }, set: { if !$0 { failure = nil } })) {
            Alert(title: Text("Export failed"), message: Text(failure ?? ""), dismissButton: .cancel(Text("OK")))
        }
    }

    private var versionFooter: String {
        guard let trim = trim else { return "Cut the recording to one stretch. The original is kept." }
        let range = clockTime(trim.start - firstFrame) + " to " + clockTime(trim.end - firstFrame)
        return original ? "The whole recording as recorded, with its first result."
                        : "The stretch from \(range), with its own result. It is made now for this export and removed from the phone once it is shared; the phone keeps only the original."
    }

    private var exportsStretch: Bool { trim != nil && !original }

    private var whatFooter: String {
        // The stretch's size is about its share of the recording (its video is made new).
        let share = exportsStretch && wholeDuration > 0 ? min(1, trim!.duration / wholeDuration) : 1
        let size = (share < 1 ? "about " : "") + ByteCountFormatter.string(fromByteCount: Int64(Double(recordingBytes) * share), countStyle: .file)
        if !hasResult {
            return "The recording: video, intrinsics, frame times, motion sensors (\(size)). The phone has no result for it yet; the recording's page computes one."
        }
        switch content {
        case .result: return stored.orbSlam3 ? "Path and map computed on this phone, from every engine that ran. Small." : "Path and map computed on this phone. Small."
        case .recording: return "Video, intrinsics, frame times and motion sensors, as stored (\(size))."
        case .both: return "The recording as stored and the result in the chosen format (\(size))."
        }
    }

    /// The results stored for the version chosen.
    private func lookAtResults() {
        stored = hasStoredResult(directory, original: original)
        if !hasResult { content = .recording }
    }

    private func look() {
        trim = RecordingTrim.of(directory)
        let times = readNumberTable(directory.appendingPathComponent("odometry.csv"))["timestamp"]?.filter { $0.isFinite } ?? []
        if let a = times.first, let b = times.last { wholeDuration = b - a; firstFrame = a }
        stored = hasStoredResult(directory, original: original)
        if startAdvanced { advanced = true }
        if !hasResult { content = .recording }
        var total: Int64 = 0
        if let files = FileManager.default.enumerator(at: directory, includingPropertiesForKeys: [.fileSizeKey]) {
            for case let url as URL in files { total += Int64((try? url.resourceValues(forKeys: [.fileSizeKey]).fileSize) ?? 0) }
        }
        recordingBytes = total
    }

    private func cleanUp() {
        if let url = archive { try? FileManager.default.removeItem(at: url) }
        archive = nil
    }

    private func export() {
        var options = ExportOptions()
        options.result = includesResult
        options.recording = content != .result || !hasResult
        options.pathFormats = otherPathFormats ? TrajectoryFormat.allCases : [pathFormat]
        options.mapFormats = [.ply] + (mapPCD ? [.pcd] : []) + (mapXYZ ? [.xyz] : [])
        options.frame = zUp ? .gravity : .firstCamera
        options.preview = withPreview
        options.original = original
        // The stretch's video, made now (Helpers/TrimmedVideo.swift); it goes with the export's folder.
        options.cutVideo = { source, target, trim in try TrimmedVideo.write(directory: source, trim: trim, to: target) }
        let directory = self.directory
        let name = directory.lastPathComponent + (exportsStretch ? "_trimmed" : "") + (options.recording ? "" : "_result")
        working = true
        DispatchQueue.global(qos: .userInitiated).async {
            var made: URL?
            var problem: String?
            do {
                let temp = FileManager.default.temporaryDirectory
                let folder = temp.appendingPathComponent(name)
                _ = try Markers.interval("export") { try exportRecording(directory, options: options, to: folder) }
                // The system packs a folder into a zip file when it is read for uploading.
                let target = temp.appendingPathComponent(name + ".zip")
                try? FileManager.default.removeItem(at: target)
                var coordinatorError: NSError?
                var copyError: Error?
                NSFileCoordinator().coordinate(readingItemAt: folder, options: [.forUploading], error: &coordinatorError) { zip in
                    do { try FileManager.default.copyItem(at: zip, to: target) } catch { copyError = error }
                }
                try? FileManager.default.removeItem(at: folder)
                if let error = coordinatorError ?? copyError { throw error }
                made = target
            } catch {
                problem = error.localizedDescription
            }
            DispatchQueue.main.async {
                working = false
                failure = problem
                archive = made
            }
        }
    }
}
