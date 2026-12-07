//
//  whole_fit: the whole-recording fit (StrayScanner/OurVIO/WholeFit.swift) on the Mac, from
//  the dumps of final_check, to compare it with the Python prototype and with ARKit.
//
//  Build: ./build.sh [<out binary>]   (Our VIO's sources, StrayScanner/OurVIO, with the app's readers of a
//         recording; ../our_vio_build.sh)
//  Run:   whole_fit <tracks> <odometry dump> <start trajectory.txt> <out.txt> [name=value ...]
//         <tracks>: final_check tracks=; <odometry dump>: final_check dumpOdometry= (.frames, .imu)
//         every=3 uses every third frame; the other names are those of WholeFitConfig.
//

import Foundation
import simd

/// All numbers of a text file, row by row; lines that do not start with a number are skipped.
func table(_ path: String, columns: Int) -> [[Double]] {
    guard var bytes = FileManager.default.contents(atPath: path).map({ [UInt8]($0) }) else {
        FileHandle.standardError.write("cannot read \(path)\n".data(using: .utf8)!); exit(1)
    }
    bytes.append(0)
    var rows: [[Double]] = []
    bytes.withUnsafeBufferPointer { buf in
        let base = UnsafeRawPointer(buf.baseAddress!).assumingMemoryBound(to: CChar.self)
        var p = UnsafeMutablePointer(mutating: base)
        while p.pointee != 0 {
            let c = UInt8(bitPattern: p.pointee)
            if c == 10 || c == 13 { p += 1; continue }
            if !(c == 45 || c == 46 || (c >= 48 && c <= 57)) {      // a header or comment
                while p.pointee != 0 && p.pointee != 10 { p += 1 }
                continue
            }
            var row: [Double] = []
            row.reserveCapacity(columns)
            while p.pointee != 0 && p.pointee != 10 {
                var end: UnsafeMutablePointer<CChar>? = nil
                let v = strtod(p, &end)
                if end == p { p += 1; continue }
                row.append(v); p = end!
                while p.pointee == 44 || p.pointee == 32 || p.pointee == 9 { p += 1 }
            }
            if row.count >= columns { rows.append(row) }
        }
    }
    return rows
}

let args = CommandLine.arguments
guard args.count >= 5 else { print("whole_fit <tracks> <odometry dump> <start trajectory.txt> <out.txt> [name=value ...]"); exit(1) }
var cfg = WholeFitConfig()
var every = 1
for a in args.dropFirst(5) {
    let kv = a.split(separator: "=", maxSplits: 1).map(String.init)
    guard kv.count == 2 else { continue }
    let v = Double(kv[1]) ?? 0
    switch kv[0] {
    case "every": every = Int(v)
    case "pixelSigma": cfg.pixelSigma = v
    case "huber": cfg.huber = v
    case "accelSigma": cfg.accelSigma = v
    case "gyroSigma": cfg.gyroSigma = v
    case "accelBiasSigma": cfg.accelBiasSigma = v
    case "gyroBiasSigma": cfg.gyroBiasSigma = v
    case "minLength": cfg.minLength = Int(v)
    case "minParallaxDeg": cfg.minParallaxDeg = v
    case "maxStartPx": cfg.maxStartPx = v
    case "rounds": cfg.rounds = Int(v)
    case "trace": cfg.trace = v != 0
    case "lambda": cfg.startLambda = v
    case "iterations": cfg.iterations = Int(v)
    case "loosen": cfg.loosen = kv[1].split(separator: ",").compactMap { Double($0) }
    default: print("unknown option \(kv[0])"); exit(1)
    }
}
cfg.log = { print($0); fflush(stdout) }

let obs = table(args[1], columns: 4)
let cam = table(args[1] + ".frames", columns: 6)
let frames = table(args[2] + ".frames", columns: 8)
let imu = table(args[2] + ".imu", columns: 7)
let start = table(args[3], columns: 8)

let kept = stride(from: 0, to: frames.count, by: every).map { $0 }
var input = WholeFitInput(time: kept.map { frames[$0][0] }, startR: [], startP: [], focal: 0,
                          obsFrame: [], obsTrack: [], obsX: [], obsY: [],
                          imuTime: imu.map { $0[0] }, gyro: imu.map { simd_double3($0[1], $0[2], $0[3]) },
                          accel: imu.map { simd_double3($0[4], $0[5], $0[6]) }, frameSigma: nil)
input.focal = cam.map { $0[2] }.sorted()[cam.count / 2]
for o in obs {
    let f = Int(o[0])
    if f % every != 0 || f >= frames.count { continue }
    input.obsFrame.append(Int32(f / every)); input.obsTrack.append(Int32(o[1]))
    input.obsX.append((o[2] - cam[f][4]) / cam[f][2]); input.obsY.append((o[3] - cam[f][5]) / cam[f][3])
}
// the start trajectory at the frames' times, held before its first and after its last pose
let ts = start.map { $0[0] * 1e-9 }
var at = 0
for t in input.time {
    let q = min(max(t, ts[0]), ts[ts.count - 1])
    while at + 2 < ts.count && ts[at + 1] < q { at += 1 }
    let a = start[at], b = start[min(at + 1, start.count - 1)]
    let w = ts.count > 1 ? min(max((q - ts[at]) / max(ts[at + 1] - ts[at], 1e-12), 0), 1) : 0
    input.startP.append(simd_double3(a[1], a[2], a[3]) * (1 - w) + simd_double3(b[1], b[2], b[3]) * w)
    let qa = simd_quatd(ix: a[4], iy: a[5], iz: a[6], r: a[7]), qb = simd_quatd(ix: b[4], iy: b[5], iz: b[6], r: b[7])
    input.startR.append(simd_double3x3(simd_slerp(qa, qb, w)))
}

let res = wholeFit(input, config: cfg)
var text = ""
for i in 0..<input.time.count {
    let q = simd_quatd(res.R[i]), p = res.p[i]
    text += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", (input.time[i] * 1e9).rounded(), p.x, p.y, p.z, q.imag.x, q.imag.y, q.imag.z, q.real)
}
try text.write(toFile: args[4], atomically: true, encoding: .utf8)
