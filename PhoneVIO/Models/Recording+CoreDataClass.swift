//
//  Recording+CoreDataClass.swift
//  PhoneVIO
//
//  One recording in the stored list (entity "Recording" of the model Stray_Scanner). Its files
//  lie in a folder of their own in the app's Documents.
//

import Foundation
import CoreData

@objc(Recording)
public class Recording: NSManagedObject {
    /// Removes the recording's folder with everything in it.
    func deleteFiles() {
        guard let folder = directoryPath(), FileManager.default.fileExists(atPath: folder.path) else { return }
        do {
            try FileManager.default.removeItem(at: folder)
        } catch let error as NSError {
            print("Could not delete \(folder.lastPathComponent). \(error), \(error.userInfo)")
        }
    }
}
