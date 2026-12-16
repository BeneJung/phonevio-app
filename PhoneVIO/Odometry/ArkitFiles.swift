//
//  ArkitFiles.swift
//  PhoneVIO odometry on the phone
//
//  How a recording was made and ARKit's path in it, read from its files, for Our VIO (its
//  `ArkitPath`, OurVIO/ArkitReference.swift) and the result pages. A recording made with the
//  camera alone (Helpers/FrameSource.swift, since 5 Dec 2026) has no ARKit path, and nothing
//  here may stand in for one: `RecordingCapture` tells the two apart, and every reader of
//  ARKit's path goes through `readArkitPath`, which gives nil for such a recording.
//
//  Foundation and simd only, with readNumberTable (Guidance/RecordingReader.swift) and the names
//  of FrameSource.swift.
//

import Foundation
import simd

/// How a recording was made, read from its files (RECORDING_FORMAT.md): with ARKit (no
/// capture.json, as every recording before 5 Dec 2026 and Stray Scanner's) or with the camera
/// alone (capture.json with "source": "direct").
///
/// The rule every reader follows: ARKit's poses exist only if odometry.csv's header has all of
/// x, y, z, qx, qy, qz, qw and the recording was not made with the camera alone. Otherwise there
/// is no ARKit path: no reference, no ARKit result, nothing ARKit-assisted.
struct RecordingCapture {
    /// `.direct` if capture.json says "direct", else `.arkit`.
    let source: CaptureSourceKind
    /// capture.json as read (the camera alone), nil without one.
    let info: [String: Any]?
    /// Whether the recording has ARKit's poses (the rule above).
    let hasArkitPath: Bool

    /// The columns of ARKit's pose in odometry.csv.
    static let poseColumns = ["x", "y", "z", "qx", "qy", "qz", "qw"]

    /// Reads capture.json and only the first line of odometry.csv.
    init(directory: URL) {
        var info: [String: Any]?
        if let data = try? Data(contentsOf: directory.appendingPathComponent(FrameSourceFiles.capture)),
           let read = try? JSONSerialization.jsonObject(with: data) as? [String: Any] {
            info = read
        }
        self.info = info
        source = (info?["source"] as? String) == CaptureSourceKind.direct.rawValue ? .direct : .arkit
        let header = RecordingCapture.header(directory.appendingPathComponent("odometry.csv"))
        hasArkitPath = source == .arkit && RecordingCapture.poseColumns.allSatisfy { header.contains($0) }
    }

    /// The column names of a table's first line, without reading the rest of the file.
    private static func header(_ url: URL) -> Set<String> {
        guard let handle = try? FileHandle(forReadingFrom: url) else { return [] }
        defer { try? handle.close() }
        var bytes = Data()
        // A header is far shorter than this; read on until its end of line all the same.
        while bytes.count < 1 << 16 {
            guard let more = try? handle.read(upToCount: 4096), !more.isEmpty else { break }
            bytes.append(more)
            if more.contains(0x0A) { break }
        }
        let line = String(decoding: bytes.prefix { $0 != 0x0A && $0 != 0x0D }, as: UTF8.self)
        return Set(line.split(separator: ",", omittingEmptySubsequences: false).map { $0.trimmingCharacters(in: .whitespaces) })
    }
}

/// ARKit's path from a recording's odometry.csv, or nil if there is none worth the name.
/// Always nil for a recording made with the camera alone (`RecordingCapture`): its odometry.csv
/// has no pose columns anyway, and nothing else may be read as ARKit's path.
/// `whole`: of a trimmed recording, the path of the whole recording (its trim editor) instead of its stretch.
func readArkitPath(_ directory: URL, whole: Bool = false) -> ArkitPath? {
    if RecordingCapture(directory: directory).source == .direct { return nil }
    let f = readNumberTable(directory.appendingPathComponent("odometry.csv"))
    guard let t = f["timestamp"], let x = f["x"], let y = f["y"], let z = f["z"],
          let qx = f["qx"], let qy = f["qy"], let qz = f["qz"], let qw = f["qw"] else { return nil }
    var out = ArkitPath()
    // A trimmed recording (Odometry/RecordingTrim.swift): ARKit's path of its stretch, as the passes see it.
    let trim = whole ? nil : RecordingTrim.of(directory)
    for k in 0..<t.count {
        let row = [t[k], x[k], y[k], z[k], qx[k], qy[k], qz[k], qw[k]]
        if row.contains(where: { !$0.isFinite }) { continue }
        if let trim = trim, !trim.keeps(t[k]) { continue }
        if let last = out.t.last, t[k] <= last { continue }
        out.t.append(t[k]); out.p.append(V3(x[k], y[k], z[k]))
        out.q.append(simd_normalize(simd_quatd(ix: qx[k], iy: qy[k], iz: qz[k], r: qw[k])))
    }
    return out.t.count >= 10 ? out : nil
}
