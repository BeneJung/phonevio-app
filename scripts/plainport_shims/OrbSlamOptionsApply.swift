//
//  OrbSlamOptionsApply.swift (check-only, NOT part of the app)
//  phonevio: tools for the Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The app's OrbSlamSwift has no OrbSlamOptions.apply(_:) (the app sets the options directly). The runner
//  (scripts/oss_run) and several checks in scripts/oss_check parse OSS_OPTIONS with it, so
//  scripts/oss_run/build.sh and scripts/oss_check/portswiftc.sh add this file to their compile lines
//  when the folder has no apply; other tools can add it to their swiftc line the same way. It knows the
//  port's options; every other name is returned as unknown, so a tool that fails on unknown names says so.
//

import Foundation

extension OrbSlamOptions {
    /// Reads options from a comma-separated list of names, e.g. "threads,registerTimes". A tunable is
    /// set with name=value. Unknown names are returned.
    mutating func apply(_ list: String) -> [String] {
        var unknown: [String] = []
        for raw in list.split(separator: ",") {
            let name = raw.trimmingCharacters(in: .whitespaces)
            switch name {
            case "": break
            case "threads": threads = true
            case "registerTimes": registerTimes = true
            default: unknown.append(name)
            }
        }
        return unknown
    }
}
