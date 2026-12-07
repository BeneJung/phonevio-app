//
//  UprightVideo.swift
//  PhoneVIO
//
//  The stored video as the person saw the scene. rgb.mp4 holds the camera's picture as the
//  sensor delivers it: upright when the phone is held in landscape with its top to the
//  left, on its side in portrait. The file says nothing about how it was held, and it stays
//  that way: the odometry on the phone, ORB-SLAM3 and the pipeline on the computer all read
//  the frames in the sensor's orientation, and a rotation flag in the file would be applied
//  by OpenCV without being asked. So the picture is turned only where it is shown, by how
//  the phone was held for most of the recording (guidance.csv, column orientation).
//

import AVFoundation
import UIKit

enum UprightVideo {
    /// How the phone was held for most of the recording; portrait if the recording does not say.
    static func hold(of directory: URL) -> HoldOrientation {
        guard let text = try? String(contentsOf: directory.appendingPathComponent("guidance.csv"), encoding: .utf8) else { return .portrait }
        var lines = text.split(whereSeparator: { $0 == "\n" || $0 == "\r\n" }).makeIterator()
        guard let head = lines.next() else { return .portrait }
        let names = head.split(separator: ",", omittingEmptySubsequences: false).map { $0.trimmingCharacters(in: .whitespaces) }
        guard let column = names.firstIndex(of: "orientation") else { return .portrait }
        var count: [HoldOrientation: Int] = [:]
        while let line = lines.next() {
            let cells = line.split(separator: ",", omittingEmptySubsequences: false)
            guard cells.count > column, let held = HoldOrientation(rawValue: cells[column].trimmingCharacters(in: .whitespaces)) else { continue }
            count[held, default: 0] += 1
        }
        return count.max { $0.value < $1.value }?.key ?? .portrait
    }

    /// Turns a picture of `size` in the sensor's orientation upright, and its size then.
    static func upright(_ size: CGSize, held: HoldOrientation) -> (transform: CGAffineTransform, size: CGSize) {
        switch held {
        case .landscape:
            return (.identity, size)
        case .landscapeFlipped:   // half a turn
            return (CGAffineTransform(a: -1, b: 0, c: 0, d: -1, tx: size.width, ty: size.height), size)
        case .portrait:           // a quarter turn clockwise
            return (CGAffineTransform(a: 0, b: 1, c: -1, d: 0, tx: size.height, ty: 0), CGSize(width: size.height, height: size.width))
        }
    }

    /// The video of a recording with the turn applied, and its size as shown. Nil while the
    /// file is not there or not closed yet (right after a recording). A video left in pieces
    /// (VideoEncoder.swift) is shown from its pieces.
    static func asset(of directory: URL) async -> (asset: AVAsset, size: CGSize)? {
        let url = directory.appendingPathComponent("rgb.mp4")
        let source: AVAsset
        if FileManager.default.fileExists(atPath: url.path) {
            source = AVURLAsset(url: url)
        } else if VideoEncoder.isLeftInPieces(directory), let pieces = VideoEncoder.piecesComposition(in: directory) {
            source = pieces
        } else {
            return nil
        }
        guard let track = try? await source.loadTracks(withMediaType: .video).first,
              let size = try? await track.load(.naturalSize),
              let duration = try? await source.load(.duration),
              size.width > 0, size.height > 0, duration.seconds > 0 else { return nil }
        let held = hold(of: directory)
        let turned = upright(size, held: held)
        let composition = AVMutableComposition()
        guard let copy = composition.addMutableTrack(withMediaType: .video, preferredTrackID: kCMPersistentTrackID_Invalid),
              (try? copy.insertTimeRange(CMTimeRange(start: .zero, duration: duration), of: track, at: .zero)) != nil else { return nil }
        copy.preferredTransform = turned.transform
        return (composition, turned.size)
    }

    private static let memory = NSCache<NSString, UIImage>()

    private static func thumbnailFile(_ directory: URL) -> URL? {
        guard let caches = FileManager.default.urls(for: .cachesDirectory, in: .userDomainMask).first else { return nil }
        let folder = caches.appendingPathComponent("thumbnails")
        try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        return folder.appendingPathComponent(directory.lastPathComponent + ".jpg")
    }

    /// A small upright picture from one second into the recording, for the list. Kept in the
    /// caches folder, not in the recording's own: that one is exported as it is.
    static func thumbnail(of directory: URL) async -> UIImage? {
        let key = directory.lastPathComponent as NSString
        if let image = memory.object(forKey: key) { return image }
        let file = thumbnailFile(directory)
        if let file = file, let image = UIImage(contentsOfFile: file.path) {
            memory.setObject(image, forKey: key)
            return image
        }
        guard let video = await asset(of: directory) else { return nil }
        let generator = AVAssetImageGenerator(asset: video.asset)
        generator.appliesPreferredTrackTransform = true
        generator.maximumSize = CGSize(width: 320, height: 320)
        let length = (try? await video.asset.load(.duration).seconds) ?? 0
        let time = CMTime(seconds: min(1, length / 2), preferredTimescale: 600)
        guard let picture = try? await generator.image(at: time).image else { return nil }
        let image = UIImage(cgImage: picture)
        memory.setObject(image, forKey: key)
        if let file = file, let data = image.jpegData(compressionQuality: 0.8) { try? data.write(to: file) }
        return image
    }

    /// Drops the stored picture of a recording that is deleted.
    static func forget(_ directory: URL) {
        memory.removeObject(forKey: directory.lastPathComponent as NSString)
        if let file = thumbnailFile(directory) { try? FileManager.default.removeItem(at: file) }
    }
}
