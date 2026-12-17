//
//  AppDaemon.swift
//  PhoneVIO
//
//  Keeps the stored list of recordings in step with the folders in the app's Documents: an
//  entry whose folder is gone (taken off the phone in the Finder or the Files app) leaves the
//  list.
//

import Foundation
import CoreData

class AppDaemon {
    private let context: NSManagedObjectContext

    init(context: NSManagedObjectContext) {
        self.context = context
    }

    /// Run when the list is shown.
    func removeDeletedEntries() {
        let recordings: [Recording]
        do {
            recordings = try context.fetch(Recording.fetchRequest())
        } catch let error as NSError {
            print("Could not read the list of recordings. \(error), \(error.userInfo)")
            return
        }
        let gone = recordings.filter { recording in
            guard let folder = recording.directoryPath() else { return false }
            return !FileManager.default.fileExists(atPath: folder.path)
        }
        if !gone.isEmpty {
            gone.forEach(context.delete)
            save("remove recordings whose folder is gone")
        }
        NotificationCenter.default.post(name: NSNotification.Name("sessionsChanged"), object: nil)
    }

    private func save(_ what: String) {
        guard context.hasChanges else { return }
        do { try context.save() } catch let error as NSError { print("Could not \(what). \(error), \(error.userInfo)") }
    }
}
