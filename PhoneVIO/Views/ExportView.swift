//
//  ExportView.swift
//  PhoneVIO
//
//  One page for everything that leaves the phone: what to include (the phone's result,
//  the recording itself or both), the format of the path, and under "Advanced" the choices
//  few people need. The files are written by ResultExport.swift, packed into a zip and
//  handed to the system's share sheet.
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

    private var hasResult: Bool { stored.full || stored.preview || stored.orbSlam3 }
    private var includesResult: Bool { content != .recording && hasResult }

    var body: some View {
        NavigationView {
            Form {
                Section(header: Text("What"), footer: Text(whatFooter)) {
                    Picker("What", selection: $content) {
                        ForEach(Content.allCases) { Text($0.rawValue).tag($0) }
                    }
                    .pickerStyle(SegmentedPickerStyle())
                    .disabled(!hasResult)
                }
                if includesResult {
                    Section(header: Text("Path format"), footer: Text(pathFormat.detail)) {
                        Picker("Format", selection: $pathFormat) {
                            ForEach(TrajectoryFormat.allCases, id: \.self) { Text($0.title).tag($0) }
                        }
                        .pickerStyle(SegmentedPickerStyle())
                    }
                    Section(footer: Text("Point cloud: PLY, in metres, colours from the camera.")) {
                        DisclosureGroup("Advanced", isExpanded: $advanced) {
                            Toggle("Z axis up", isOn: $zUp)
                            Text(zUp ? "z up, x along the first view, origin at the start."
                                     : "First camera view: x right, y down, z forward.")
                                .font(.footnote).foregroundColor(.secondary)
                            Toggle("All path formats", isOn: $otherPathFormats)
                            Toggle("Point cloud as PCD too", isOn: $mapPCD)
                            Toggle("Point cloud as XYZ too", isOn: $mapXYZ)
                            if stored.full && stored.preview {
                                Toggle("Live preview too", isOn: $withPreview)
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

    private var whatFooter: String {
        let size = ByteCountFormatter.string(fromByteCount: recordingBytes, countStyle: .file)
        if !hasResult {
            return "Video, intrinsics, frame times, motion data (\(size)). No result yet."
        }
        switch content {
        case .result: return stored.orbSlam3 ? "Path and point cloud from each engine. Small." : "Path and point cloud. Small."
        case .recording: return "Video, intrinsics, frame times, motion data (\(size))."
        case .both: return "Recording and result (\(size))."
        }
    }

    private func look() {
        stored = hasStoredResult(directory)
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
        let directory = self.directory
        let name = directory.lastPathComponent + (options.recording ? "" : "_result")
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
