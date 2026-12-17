//
//  RecordingTrim.swift
//  PhoneVIO odometry on the phone
//
//  A recording cut to one stretch, without touching its files (16 Dec 2026). The cut is two
//  times on the clock of the frames (odometry.csv), each that of a frame, stored in trim.json
//  in the recording's folder. Nothing of the recording is copied or removed: the passes read
//  the stretch (`readPassFrames`, `readPassImu` in Guidance/RecordingReader.swift), the result
//  of the stretch is stored beside the original one (phone_vio/trimmed), and an export of the
//  stretch is made when it is asked for (ResultExport.swift) and removed once it is shared.
//  Resetting removes trim.json and phone_vio/trimmed: the recording and its first result are
//  as they were.
//
//  Foundation only: compiled with ResultExport.swift into scripts/export_check, and with
//  Odometry/*.swift into the other checks.
//

import Foundation

struct RecordingTrim: Equatable {
    /// s, the time of the first frame kept (odometry.csv's clock).
    var start: Double
    /// s, the time of the last frame kept.
    var end: Double

    static let fileName = "trim.json"
    /// The result of the stretch, beside the recording's own result in phone_vio.
    static let resultsName = "trimmed"
    /// s of IMU kept before the first frame, so that the passes start on the stretch as they
    /// start on a recording: the IMU of a recording starts a little before its first frame, and
    /// both passes take only frames with IMU samples on both sides.
    static let imuLead = 0.5
    /// The shortest stretch that can be kept: both passes need some seconds to start.
    static let shortest = 3.0

    var duration: Double { end - start }

    /// The trim of the recording in `directory`, or nil if it is not trimmed.
    static func of(_ directory: URL) -> RecordingTrim? {
        guard let data = try? Data(contentsOf: directory.appendingPathComponent(fileName)),
              let info = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
              let start = (info["start_s"] as? NSNumber)?.doubleValue, let end = (info["end_s"] as? NSNumber)?.doubleValue,
              start.isFinite, end.isFinite, end > start else { return nil }
        return RecordingTrim(start: start, end: end)
    }

    /// Stores the trim. A result of an earlier, other trim is removed: it belongs to another stretch.
    func save(to directory: URL) throws {
        if RecordingTrim.of(directory) != self { try? FileManager.default.removeItem(at: RecordingTrim.resultsFolder(directory)) }
        let info: [String: Any] = ["version": 1, "start_s": start, "end_s": end, "imu_lead_s": RecordingTrim.imuLead]
        let data = try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
        try data.write(to: directory.appendingPathComponent(RecordingTrim.fileName), options: .atomic)
    }

    /// Back to the whole recording: the trim and the result of the stretch are removed.
    static func reset(_ directory: URL) {
        try? FileManager.default.removeItem(at: directory.appendingPathComponent(fileName))
        try? FileManager.default.removeItem(at: resultsFolder(directory))
    }

    /// Where the result of the stretch is stored.
    static func resultsFolder(_ directory: URL) -> URL {
        directory.appendingPathComponent("phone_vio").appendingPathComponent(resultsName, isDirectory: true)
    }

    /// A cut from two times, each moved to the nearest frame of `frameT` (the frames' times,
    /// in order). Nil if fewer than two frames lie between them.
    static func snapped(start: Double, end: Double, to frameT: [Double]) -> RecordingTrim? {
        let t = frameT.filter { $0.isFinite }
        guard t.count >= 2 else { return nil }
        func nearest(_ x: Double) -> Double { t.min { abs($0 - x) < abs($1 - x) }! }
        let a = nearest(min(start, end)), b = nearest(max(start, end))
        return b > a ? RecordingTrim(start: a, end: b) : nil
    }

    /// Whether the cut keeps the whole recording (the frames of `frameT`), so that it is no cut.
    func keepsAll(of frameT: [Double]) -> Bool {
        let t = frameT.filter { $0.isFinite }
        guard let first = t.first, let last = t.last else { return true }
        return start <= first + 1e-6 && end >= last - 1e-6
    }

    /// Whether a frame at `t` is kept.
    func keeps(_ t: Double) -> Bool { t >= start - 1e-6 && t <= end + 1e-6 }

    /// odometry.csv (as `readNumberTable` reads it) for the passes: the rows after the last frame
    /// kept are left out, and the rows before the first get the time -infinity. Those stay, so
    /// that picture k of the video still belongs to row k; no pass takes a frame at -infinity
    /// (both choose frames by their time, and only frames with IMU samples on both sides). With
    /// the first row at -infinity the pieces from before the recording are not read either
    /// (`prerollParts` takes pieces before the first frame): they lie before the stretch.
    func framesForPass(_ table: [String: [Double]]) -> [String: [Double]] {
        guard let t = table["timestamp"] else { return table }
        let n = (t.lastIndex { $0.isFinite && $0 <= end + 1e-6 } ?? -1) + 1
        var out: [String: [Double]] = [:]
        for (name, column) in table {
            out[name] = column.count == t.count ? Array(column[0..<n]) : column
        }
        if var times = out["timestamp"] {
            for k in times.indices where !(times[k] >= start - 1e-6) { times[k] = -.infinity }
            out["timestamp"] = times
        }
        return out
    }

    /// imu.csv (as `readNumberTable` reads it) for the passes: from `imuLead` s before the first
    /// frame kept to as long after the last.
    func imuForPass(_ table: [String: [Double]]) -> [String: [Double]] {
        guard let t = table["timestamp"] else { return table }
        let keep = t.indices.filter { t[$0] >= start - RecordingTrim.imuLead && t[$0] <= end + RecordingTrim.imuLead }
        var out: [String: [Double]] = [:]
        for (name, column) in table { out[name] = column.count == t.count ? keep.map { column[$0] } : column }
        return out
    }

    /// The lines of a table (text with a header line and the time in the column `timestamp`)
    /// whose time lies from `from` to `to`; the header and lines without a time stay. The text of
    /// each line is kept as it was. Nil for a table without a column `timestamp` (camera_matrix.csv).
    static func lines(_ text: String, from: Double, to: Double) -> String? {
        var lines = text.split(separator: "\n", omittingEmptySubsequences: false).map(String.init)
        guard !lines.isEmpty else { return nil }
        let head = lines.removeFirst()
        let names = head.split(separator: ",", omittingEmptySubsequences: false).map { $0.trimmingCharacters(in: .whitespaces) }
        guard let column = names.firstIndex(of: "timestamp") else { return nil }
        var out = [head]
        for line in lines {
            if line.isEmpty { continue }
            let cells = line.split(separator: ",", omittingEmptySubsequences: false)
            if column < cells.count, let t = Double(cells[column].trimmingCharacters(in: .whitespaces)), t.isFinite {
                if t < from || t > to { continue }
            }
            out.append(line)
        }
        return out.joined(separator: "\n") + "\n"
    }
}

/// Where the result shown for the recording in `directory` is stored: phone_vio, or its stretch's
/// result (phone_vio/trimmed) while the recording is trimmed. Every reader and writer of a result
/// after the recording goes through this; what is written while recording (live_*, the work during
/// the recording) stays in phone_vio, as it is of the whole recording.
func resultsFolder(_ directory: URL) -> URL {
    RecordingTrim.of(directory) == nil ? directory.appendingPathComponent("phone_vio") : RecordingTrim.resultsFolder(directory)
}
