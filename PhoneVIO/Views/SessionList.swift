//
//  SessionList.swift
//  PhoneVIO
//
//  The start page: the recordings, newest first, and the way to a new one.
//

import SwiftUI
import CoreData

class SessionListViewModel: ObservableObject {
    private var dataContext: NSManagedObjectContext?
    @Published var sessions: [Recording] = []

    init() {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return }
        dataContext = appDelegate.persistentContainer.viewContext
        self.sessions = []
        NotificationCenter.default.addObserver(self, selector: #selector(sessionsChanged), name: NSNotification.Name("sessionsChanged"), object: nil)
    }

    deinit {
        NotificationCenter.default.removeObserver(self)
    }

    func fetchSessions() {
        let request = NSFetchRequest<NSManagedObject>(entityName: "Recording")
        request.sortDescriptors = [NSSortDescriptor(key: "createdAt", ascending: false)]
        do {
            let fetched: [NSManagedObject] = try dataContext?.fetch(request) ?? []
            sessions = fetched.map { session in
                return session as! Recording
            }

        } catch let error as NSError {
            print("Something went wrong. Error: \(error), \(error.userInfo)")
        }
    }

    @objc func sessionsChanged() {
        fetchSessions()
    }

    /// Gives a recording a name; an empty one takes it away, and the date is shown again.
    func rename(_ recording: Recording, to name: String) {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        recording.name = trimmed.isEmpty ? nil : trimmed
        do {
            try dataContext?.save()
        } catch let error as NSError {
            print("Could not rename recording. \(error), \(error.userInfo)")
        }
    }

    /// Removes a recording: its folder with video and results, and its entry in the list.
    func delete(_ recording: Recording) {
        if let directory = recording.directoryPath() { UprightVideo.forget(directory) }
        recording.deleteFiles()
        dataContext?.delete(recording)
        do {
            try dataContext?.save()
        } catch let error as NSError {
            print("Could not delete recording. \(error), \(error.userInfo)")
        }
        fetchSessions()
    }
}

struct SessionList: View {
    @StateObject private var viewModel = SessionListViewModel()
    @State private var showingSettings = false
    @State private var deleting: Recording?
    @State private var exporting: Recording?
    @State private var renaming: Recording?
    @State private var newName = ""
    @State private var rowsRefresh = 0
    /// The tutorial: started when the app is first opened, and again from the settings.
    @ObservedObject private var tutorial = TutorialGuide.shared

    var body: some View {
        NavigationStack {
            Group {
                if viewModel.sessions.isEmpty {
                    ContentUnavailableView {
                        Label("No recordings yet", systemImage: "video")
                    } description: {
                        Text("Tap New recording to make the first one. It will appear here with its path and map.")
                    } actions: {
                        // Nothing to look at yet: the film of the method is the thing to open.
                        NavigationLink { StoryPage() } label: {
                            Label("Inside \(MethodNames.own)", systemImage: "play.circle.fill")
                        }
                        .tint(Color.appAccent)
                    }
                } else {
                    List {
                        ForEach(viewModel.sessions, id: \.objectID) { recording in
                            NavigationLink(value: recording) {
                                SessionRow(session: recording, refresh: rowsRefresh)
                            }
                            .listRowBackground(Color.appSurface)
                            // A long press: what can be done with a recording without opening it.
                            .contextMenu {
                                Button {
                                    newName = recording.customName ?? ""
                                    renaming = recording
                                } label: { Label("Rename", systemImage: "pencil") }
                                Button { exporting = recording } label: { Label("Export", systemImage: "square.and.arrow.up") }
                                // A trimmed recording back to the whole one (Odometry/RecordingTrim.swift): nothing was deleted.
                                if let directory = recording.directoryPath(), RecordingTrim.of(directory) != nil {
                                    Button {
                                        RecordingTrim.reset(directory)
                                        rowsRefresh += 1
                                    } label: { Label("Back to the original", systemImage: "arrow.uturn.backward") }
                                }
                                Button(role: .destructive) { deleting = recording } label: { Label("Delete", systemImage: "trash") }
                            }
                            .swipeActions(edge: .trailing, allowsFullSwipe: false) {
                                // Not the destructive role: the row stays until the question is answered.
                                Button { deleting = recording } label: { Label("Delete", systemImage: "trash") }
                                    .tint(Color.appDanger)
                            }
                        }
                    }
                    .listStyle(.insetGrouped)
                    .listRowSpacing(10)
                    .scrollContentBackground(.hidden)
                    // Room under the last card for the floating button.
                    .contentMargins(.bottom, 90, for: .scrollContent)
                }
            }
            .frame(maxWidth: .infinity, maxHeight: .infinity)
            .background(Color.appBackground.ignoresSafeArea())
            .navigationTitle("Recordings")
            // Back from a recording's page: its trim and path may have changed.
            .onAppear { rowsRefresh += 1 }
            .toolbar {
                // The film of the method: opposite the gear, on the app's first page.
                ToolbarItem(placement: .topBarLeading) {
                    NavigationLink { StoryPage() } label: {
                        Text("Inside \(MethodNames.own)")
                    }
                    .accessibilityLabel("Inside \(MethodNames.own)")
                    .tint(Color.appText)
                }
                ToolbarItem(placement: .topBarTrailing) {
                    Button { showingSettings = true } label: { Image(systemName: "gearshape").tutorialTarget(.settingsButton) }
                        .accessibilityLabel("Settings")
                        .tint(Color.appText)
                }
            }
            .overlay { TutorialOverlay() }
            .safeAreaInset(edge: .bottom) {
                VStack(spacing: 10) {
                    TutorialNewRecordingHint()
                    TutorialAgainHint()
                    NewRecordingButton()
                }
                .padding(.bottom, 12)
            }
            .navigationDestination(for: Recording.self) { recording in
                if let directory = recording.directoryPath() {
                    RecordingPage(model: ResultModel(directory: directory), title: recording.title, recorded: recording.dateTitle,
                                  rename: RecordingRename(current: { recording.customName ?? "" },
                                                          apply: { viewModel.rename(recording, to: $0); return recording.title }),
                                  onDelete: { viewModel.delete(recording) })
                }
            }
            // The settings page, pushed as from the recording page's gear: one page, no sheet.
            .navigationDestination(isPresented: $showingSettings) { SettingsPage() }
            .sheet(item: $exporting) { recording in
                if let directory = recording.directoryPath() {
                    ExportView(directory: directory) { exporting = nil }
                }
            }
            .alert("Rename recording", isPresented: Binding(get: { renaming != nil }, set: { if !$0 { renaming = nil } })) {
                TextField("Name", text: $newName)
                Button("Save") {
                    if let recording = renaming { viewModel.rename(recording, to: newName) }
                    renaming = nil
                }
                Button("Cancel", role: .cancel) { renaming = nil }
            } message: {
                Text(RecordingRename.hint)
            }
            .confirmsDeletingRecording(isPresented: Binding(get: { deleting != nil }, set: { if !$0 { deleting = nil } })) {
                if let recording = deleting { viewModel.delete(recording) }
                deleting = nil
            }
            // Its welcome page; swiped down, it is closed without the tour.
            .sheet(isPresented: Binding(get: { tutorial.stage == .welcome },
                                        set: { if !$0 && tutorial.stage == .welcome { tutorial.closeWelcome(tour: false) } })) {
                TutorialWelcome { tutorial.closeWelcome(tour: $0) }
            }
            // The tour starts on this page, also when asked for in the settings.
            .onChange(of: tutorial.stage) { _, stage in
                if stage == .newRecording { showingSettings = false }
            }
            .onAppear {
                viewModel.fetchSessions()
                (UIApplication.shared.delegate as? AppDelegate)?.appDaemon?.removeDeletedEntries()
            }
        }
    }
}

/// The way to the camera page: amber Liquid Glass from iOS 26 on, a plain amber capsule before.
struct NewRecordingButton: View {
    private var label: some View {
        Label("New recording", systemImage: "record.circle")
            .textFont(.title)
            .textTone(.onAccent)
    }

    var body: some View {
        if #available(iOS 26.0, *) {
            NavigationLink(destination: NewSessionView()) {
                label.padding(.horizontal, 12).padding(.vertical, 8)
            }
            .buttonStyle(.glassProminent)
            .tint(Color.appAccentFill)
        } else {
            NavigationLink(destination: NewSessionView()) {
                label
                    .padding(.horizontal, 28)
                    .padding(.vertical, 16)
                    .background(Color.appAccentFill, in: Capsule())
                    .shadow(color: .black.opacity(0.25), radius: 10, y: 4)
            }
        }
    }
}

struct SessionList_Previews: PreviewProvider {
    static var previews: some View {
        SessionList()
    }
}
