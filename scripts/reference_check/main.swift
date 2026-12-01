//
//  How far a stored path is from ARKit's path of the same recording, as the app works it
//  out (ArkitReference.swift). The Mac check of the comparison and of the choice between runs.
//
//  build:  swiftc -O ../../StrayScanner/Guidance/LiveTracker.swift ../../StrayScanner/Guidance/RecordingPass.swift \
//              ../../StrayScanner/Odometry/*.swift main.swift -o reference_check
//  usage:  reference_check <recording folder> <trajectory.txt> [more trajectories ...]
//  output: per trajectory: pairs, share covered, distance [cm] without and with the size
//          corrected, the size factor, the score; then which one the app would keep.
//
import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: reference_check <recording folder> <trajectory.txt> ..."); exit(1) }
guard let reference = readArkitPath(URL(fileURLWithPath: args[1])) else { print("no ARKit path in \(args[1])"); exit(2) }
print(String(format: "ARKit: %d poses, %.2f m in %.1f s, fastest %.2f m/s", reference.t.count, reference.length,
             reference.t[reference.t.count - 1] - reference.t[0], reference.fastest))
var best: (score: Double, name: String)?
for name in args.dropFirst(2) {
    let poses = readStoredTrajectory(URL(fileURLWithPath: name))
    guard let c = compareToArkit(ns: poses.map { $0.ns }, p: poses.map { $0.p }, reference: reference) else {
        print("\(name): not comparable (\(poses.count) poses)")
        continue
    }
    let score = arkitScore(c)
    print(String(format: "%@: %d pairs, covers %.0f %%, %.1f cm, size x %.3f, then %.1f cm, score %.3f", name, c.pairs,
                 100 * c.covered, 100 * c.rmse, c.scale, 100 * c.rmseScaled, score))
    if best == nil || score < best!.score { best = (score, name) }
}
if let best = best, args.count > 3 { print("kept: \(best.name)") }
