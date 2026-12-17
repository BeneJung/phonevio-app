//
//  AppDaemon.swift
//  PhoneVIO
//
//  Keeps the stored list of recordings in step with the folders in the app's Documents: an
//  entry whose folder is gone (taken off the phone in the Finder or the Files app) leaves the
//  list, and a folder the app did not come to save (DatasetEncoder.recoverOpen) joins it.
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
        recoverOpenRecordings(known: Set(recordings.compactMap(\.id)), count: recordings.count - gone.count)
        NotificationCenter.default.post(name: NSNotification.Name("sessionsChanged"), object: nil)
    }

    /// Recordings whose app ended before they were saved go into the list, with what was
    /// written: the video in pieces or in fragments is read up to the end of the last one, the
    /// rows after it are left without pictures.
    private func recoverOpenRecordings(known: Set<UUID>, count: Int) {
        var number = count
        for found in DatasetEncoder.recoverOpen(known: known) {
            number += 1
            let recording = Recording(context: context)
            recording.id = found.id
            recording.createdAt = found.started
            recording.duration = found.duration
            recording.name = "Recording \(number) (recovered)"
            recording.rgbFilePath = found.directory.lastPathComponent + "/rgb.mp4"
            recording.depthFilePath = found.directory.lastPathComponent + "/depth/"
            print("Recovered a recording the app did not come to save: \(found.directory.lastPathComponent)")
        }
        save("save recovered recordings")
    }

    private func save(_ what: String) {
        guard context.hasChanges else { return }
        do { try context.save() } catch let error as NSError { print("Could not \(what). \(error), \(error.userInfo)") }
    }
}
