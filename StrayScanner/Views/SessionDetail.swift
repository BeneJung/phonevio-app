//
//  SessionDetailView.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 12/30/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//

import SwiftUI
import AVKit
import CoreData

class SessionDetailViewModel: ObservableObject {
    private var dataContext: NSManagedObjectContext?

    init() {
        let appDelegate = UIApplication.shared.delegate as? AppDelegate
        self.dataContext = appDelegate?.persistentContainer.viewContext
    }
    
    func title(recording: Recording) -> String {
        let dateFormatter = DateFormatter()
        dateFormatter.dateStyle = .long
        dateFormatter.timeStyle = .short
        
        if let created = recording.createdAt {
            return dateFormatter.string(from: created)
        } else {
            return recording.name ?? "Recording"
        }
    }

    func delete(recording: Recording) {
        recording.deleteFiles()
        self.dataContext?.delete(recording)
        do {
            try self.dataContext?.save()
        } catch let error as NSError {
            print("Could not save recording. \(error), \(error.userInfo)")
        }
    }
}

struct SessionDetailView: View {
    @ObservedObject var viewModel = SessionDetailViewModel()
    var recording: Recording
    @Environment(\.presentationMode) var presentationMode: Binding<PresentationMode>
    @State private var showingShareSheet = false
    @State private var tempPackageURL: URL?
    @State private var isCreatingPackage = false
    @State private var player: AVPlayer?
    @State private var shareError: String?
    @State private var showingPath = false
    @State private var showingExport = false
    @State private var showingOrbSlam = false

    let defaultUrl = URL(fileURLWithPath: "")

    var body: some View {
        let width = UIScreen.main.bounds.size.width
        let height = width * 0.75
        ZStack {
        Color("BackgroundColor")
            .edgesIgnoringSafeArea(.all)
        VStack {
            VideoPlayer(player: player ?? AVPlayer(url: defaultUrl))
                .frame(width: width, height: height)
                .padding(.horizontal, 0.0)
                .onAppear {
                    if player == nil {
                        player = AVPlayer(url: recording.absoluteRgbPath() ?? defaultUrl)
                    }
                }
            
            HStack(spacing: 20) {
                Button(action: { showingExport = true }) {
                    HStack {
                        Image(systemName: "square.and.arrow.up")
                        Text("Export")
                            .fixedSize()
                    }
                    .frame(minWidth: 100)
                }
                
                Button(action: deleteItem) {
                    Text("Delete").foregroundColor(Color("DangerColor"))
                }
            }
            .padding(.top, 20)
            Button(action: { showingPath = true }) {
                HStack {
                    Image(systemName: "point.topleft.down.curvedto.point.bottomright.up")
                    Text("Path and map on this phone")
                }
            }
            .padding(.top, 16)
            Spacer().frame(height: 0)
            .fullScreenCover(isPresented: $showingPath) {
                if let directory = recording.directoryPath() {
                    PathOnPhoneView(directory: directory) { showingPath = false }
                        .edgesIgnoringSafeArea(.all)
                }
            }
            if orbSlamAvailable {
                Button(action: { showingOrbSlam = true }) {
                    HStack {
                        Image(systemName: "point.3.connected.trianglepath.dotted")
                        Text("ORB-SLAM3 on this phone")
                    }
                }
                .padding(.top, 12)
                .fullScreenCover(isPresented: $showingOrbSlam) {
                    if let directory = recording.directoryPath() {
                        PathOnPhoneView(directory: directory, engine: .orbSlam3) { showingOrbSlam = false }
                            .edgesIgnoringSafeArea(.all)
                    }
                }
            }
        }
        .navigationBarTitle(viewModel.title(recording: recording))
        .background(Color("BackgroundColor"))
        .sheet(isPresented: $showingExport) {
            if let directory = recording.directoryPath() {
                ExportView(directory: directory) { showingExport = false }
            }
        }
        .sheet(isPresented: $showingShareSheet) {
            if let packageURL = tempPackageURL {
                ShareSheet(activityItems: [packageURL]) { activityType, completed, returnedItems, activityError in
                    DispatchQueue.main.async {
                        // Clean up temporary package after sharing
                        try? FileManager.default.removeItem(at: packageURL)
                        tempPackageURL = nil
                        showingShareSheet = false
                    }
                }
            }
        }
        .alert("Export Failed", isPresented: Binding(
            get: { shareError != nil },
            set: { if !$0 { shareError = nil } }
        )) {
            Button("OK", role: .cancel) { shareError = nil }
        } message: {
            Text(shareError ?? "")
        }
        }
    }

    func deleteItem() {
        viewModel.delete(recording: recording)
        self.presentationMode.wrappedValue.dismiss()
    }
    
    func shareItem() {
        isCreatingPackage = true
        
        Task {
            do {
                let packageURL = try await ShareUtility.createShareableArchive(for: recording)
                await MainActor.run {
                    tempPackageURL = packageURL
                    isCreatingPackage = false
                    showingShareSheet = true
                }
            } catch {
                await MainActor.run {
                    isCreatingPackage = false
                    shareError = error.localizedDescription
                }
            }
        }
    }
}

/// The result view of the recording screen for a stored recording: computes path and map
/// from the stored video and shows them.
struct PathOnPhoneView: UIViewRepresentable {
    let directory: URL
    var engine = ResultEngine.own
    let onDone: () -> Void

    final class Coordinator {
        var results: ResultCoordinator?
    }

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> UIView {
        let host = PathHostView()
        let result = host.result
        result.directory = directory
        let results = ResultCoordinator(view: result, directory: directory, waitForVideo: 0)
        context.coordinator.results = results
        result.onDone = {
            results.cancel()
            onDone()
        }
        // What was computed before is shown as it is; only what is missing is computed.
        var have = false
        for other in ResultEngine.available {
            if let stored = storedSummary(directory, engine: other) {
                result.show(stored, engine: other)
                have = have || other == engine
            }
        }
        result.select(engine)
        if !have { results.compute(engine) }
        return host
    }

    func updateUIView(_ uiView: UIView, context: Context) {}

    static func dismantleUIView(_ uiView: UIView, coordinator: Coordinator) { coordinator.results?.cancel() }
}

final class PathHostView: UIView {
    let result = MapResultView()

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = .black
        addSubview(result)
    }

    required init?(coder: NSCoder) { fatalError("not used") }

    override func layoutSubviews() {
        super.layoutSubviews()
        result.layout(in: bounds.inset(by: safeAreaInsets), orientation: .portrait)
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

struct SessionDetailView_Previews: PreviewProvider {
    static var recording: Recording = { () -> Recording in
        let rec = Recording()
        rec.id = UUID()
        rec.name = "Placeholder name"
        rec.createdAt = Date()
        rec.duration = 30.0
        return rec
    }()

    static var previews: some View {
        SessionDetailView(recording: recording)
    }
}
