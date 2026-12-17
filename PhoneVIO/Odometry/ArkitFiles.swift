//
//  ArkitFiles.swift
//  PhoneVIO odometry on the phone
//
//  ARKit's path in a recording, read from its odometry.csv, for Our VIO (`ArkitPath`,
//  OurVIO/ArkitReference.swift) and the result pages. Foundation and simd only, with
//  readNumberTable (Guidance/RecordingReader.swift).
//

import Foundation
import simd

/// ARKit's path from a recording's odometry.csv, or nil if there is none worth the name (a
/// recording made without ARKit by an older version of the app has no pose columns).
/// `whole`: of a trimmed recording, the path of the whole recording (its trim editor) instead of its stretch.
func readArkitPath(_ directory: URL, whole: Bool = false) -> ArkitPath? {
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
