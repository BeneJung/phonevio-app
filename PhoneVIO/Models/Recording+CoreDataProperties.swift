//
//  Recording+CoreDataProperties.swift
//  PhoneVIO
//
//  The stored fields of a recording, and where its files are. The paths are stored relative
//  to the app's Documents, whose place changes when the app is reinstalled.
//

import Foundation
import CoreData

extension Recording: Identifiable {
    @nonobjc public class func fetchRequest() -> NSFetchRequest<Recording> {
        NSFetchRequest<Recording>(entityName: "Recording")
    }

    @NSManaged public var id: UUID?
    @NSManaged public var name: String?
    @NSManaged public var createdAt: Date?
    @NSManaged public var duration: Double
    /// "<folder>/rgb.mp4".
    @NSManaged public var rgbFilePath: String?
    /// "<folder>/depth/".
    @NSManaged public var depthFilePath: String?

    private static var documents: URL { FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0] }

    /// The recording's folder.
    func directoryPath() -> URL? { absoluteRgbPath()?.deletingLastPathComponent() }

    func absoluteRgbPath() -> URL? { rgbFilePath.map { URL(fileURLWithPath: $0, relativeTo: Recording.documents) } }

    func absoluteDepthPath() -> URL? { depthFilePath.map { URL(fileURLWithPath: $0, relativeTo: Recording.documents) } }
}
