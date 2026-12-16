//
//  Writes an export of a recording as the app's export page does (ResultExport.swift).
//
//  build:  ../our_vio_build.sh export_check --alone ../../PhoneVIO/Odometry/ResultExport.swift ../../PhoneVIO/Odometry/RecordingTrim.swift main.swift
//          (with Our VIO's sources, PhoneVIO/OurVIO, for Maths.swift)
//  usage:  export_check <recording folder> <target folder> [path=tum,euroc,kitti] [map=ply,pcd,xyz]
//              [frame=gravity|firstCamera] [recording=0|1] [result=0|1] [preview=0|1]
//
import Foundation

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: export_check <recording folder> <target folder> [name=value ...]"); exit(1) }
var options = ExportOptions()
for a in args.dropFirst(3) {
    let kv = a.split(separator: "=").map(String.init)
    switch kv[0] {
    case "path": options.pathFormats = kv[1].split(separator: ",").compactMap { TrajectoryFormat(rawValue: String($0)) }
    case "map": options.mapFormats = kv[1].split(separator: ",").compactMap { MapFormat(rawValue: String($0)) }
    case "frame": options.frame = WorldFrame(rawValue: kv[1])!
    case "recording": options.recording = kv[1] == "1"
    case "result": options.result = kv[1] == "1"
    case "preview": options.preview = kv[1] == "1"
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
do {
    let files = try exportRecording(URL(fileURLWithPath: args[1]), options: options, to: URL(fileURLWithPath: args[2]))
    print(files.joined(separator: " "))
} catch {
    print("failed: \(error.localizedDescription)"); exit(2)
}
