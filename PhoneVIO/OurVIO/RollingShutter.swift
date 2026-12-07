//
//  RollingShutter.swift
//  Our VIO
//
//  The readout time of the sensor, measured from a recording by the odometry itself
//  (docs/OWN_VIO.md, "The readout time from the odometry", 1 Dec 2026).
//
//  The sensor reads a picture row by row. A point in the row a share s of the picture's
//  height below the middle (s from -0.5 to 0.5) is seen at the frame's time + s * readout.
//  iOS does not say what the readout time is, and the usual estimate (image motion against
//  the gyro, for a camera that only turns) needs fast turns in front of a far scene.
//
//  What works on an ordinary hand-held recording: correct the rays for a candidate readout
//  time, run the odometry, and count the points that fit the camera's position, summed
//  over all frames. With the wrong readout time the rays of a frame do not belong to one
//  instant, fewer points fit, and the odometry rejects them. The count has its peak at the
//  true readout time; a parabola through the highest counts gives its place.
//
//  Checked by putting a rolling shutter of known readout time into real recordings
//  (+20 and -15 ms): the peak moves by 17.4 and -14.9 ms on one recording, by about 20 and
//  -14 ms on two others.
//
//  That check cannot show a bias (correcting by c what was put in as x is correcting by c - x).
//  On 2 Dec 2026 the same counting was tried on the camera delay, whose value is known: it
//  missed by 10 ms on one of five recordings and had no peak on another, while the misfit left
//  by the whole-recording fit found it. That misfit gives 2 to 3 ms (17 Pro) and 5 ms (SE);
//  take this file's result as rough (docs/OWN_VIO.md, "Fitting points against misfit").
//  Since 3 Dec the whole fit finds the readout time as one of its unknowns
//  (`WholeFitConfig.estimateCamera`); that is the measurement to prefer.
//
//  Tried first and not kept: reading the readout time off the errors of the map points
//  (error = readout * s * image velocity, least squares). Of 20 ms put in, 0.7 ms were
//  found per round, because the odometry has already rejected the observations that the
//  rolling shutter moved most.
//

import Foundation

public struct ReadoutScan {
    public var readout: Double                           // s, signed: negative if the sensor reads from the bottom row up
    public var trusted: Bool                             // the counts have a peak inside the range tried
    public var counts: [(readout: Double, fitting: Int)] // per candidate
}

/// The place of the peak of the counts: a parabola through the candidates whose count is
/// within `within` of the highest.
public func readoutPeak(_ counts: [(readout: Double, fitting: Int)], within: Double = 0.88) -> ReadoutScan {
    let top = counts.map { $0.fitting }.max() ?? 0
    let best = counts.first { $0.fitting == top }?.readout ?? 0
    let near = counts.filter { Double($0.fitting) >= within * Double(top) }
    guard near.count >= 4, let lo = counts.map({ $0.readout }).min(), let hi = counts.map({ $0.readout }).max() else {
        return ReadoutScan(readout: best, trusted: false, counts: counts)
    }
    // Least squares for y = a x^2 + b x + c, x in ms so that the sums stay of one size.
    var s = [Double](repeating: 0, count: 5), r = [Double](repeating: 0, count: 3)
    for c in near {
        let x = 1000 * c.readout, y = Double(c.fitting) / Double(top)
        var xp = 1.0
        for k in 0..<5 { s[k] += xp; if k < 3 { r[k] += xp * y }; xp *= x }
    }
    guard let sol = choleskySolve([s[4], s[3], s[2], s[3], s[2], s[1], s[2], s[1], s[0]], [r[2], r[1], r[0]]), sol[0] < 0 else {
        return ReadoutScan(readout: best, trusted: false, counts: counts)
    }
    let peak = -sol[1] / (2 * sol[0]) / 1000
    if peak <= lo || peak >= hi { return ReadoutScan(readout: best, trusted: false, counts: counts) }
    return ReadoutScan(readout: peak, trusted: true, counts: counts)
}
