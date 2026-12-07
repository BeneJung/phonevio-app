//
//  WholeFit.swift
//  One fit over a whole recording: every frame's pose and velocity, every track's point, one
//  gyroscope and accelerometer bias, fitted together. Consecutive frames are tied by the
//  integrated motion sensors, every tracked point by where it is seen. It starts from a
//  finished path (the recording pass). There is no map to lose, and what a frame is trusted
//  with is a weight per frame.
//
//  Ported from code/experiments/batch/batch_vio.py (which uses GTSAM); reasoning and
//  measurements in docs/OWN_VIO.md, "One fit over the whole recording". Nothing here needs a
//  library beyond simd and Accelerate's dot product.
//
//  How it is solved: Levenberg-Marquardt. The points are eliminated first (each point only
//  meets the frames that see it), which leaves a system over the frames (9 unknowns each) and
//  the bias (6). A track has no gaps, so two frames share an entry exactly when a track
//  reaches from one to the other: the matrix is a band of varying width with the bias as a
//  border, and its Cholesky factor fills nothing outside that shape (`Skyline`).
//

import Accelerate
import Foundation
import simd

public struct WholeFitConfig {
    public var pixelSigma = 0.5          // px at the tracker's rows
    public var huber = 1.5               // in sigmas
    public var accelSigma = 0.01         // m/s^2 per sample at the IMU's rate
    public var gyroSigma = 0.001         // rad/s per sample
    public var accelBiasSigma = 0.15     // m/s^2, prior on the accelerometer bias
    public var gyroBiasSigma = 0.02      // rad/s
    public var minLength = 4             // frames a track must have
    public var minParallaxDeg = 1.0      // for a track to get a point
    public var maxStartPx = 4.0          // a track whose point misses by more at the start is left out
    public var rounds = 4                // fit, then choose the tracks again with the new poses
    public var loosen: [Double] = [10, 3, 1]   // factor on both IMU sigmas per round; the rest 1
    public var iterations = 100
    public var relativeTolerance = 1e-5
    public var gravity = 9.81
    public var startLambda = 1e-4
    public var tieHuber = 1.5            // in sigmas, for ARKit's steps: where ARKit moves its path at once, the step is not believed
    // m, a place seen again. Far tighter than the pictures locate it (a centimetre or two):
    // the 200 000 observations claim more than they know, since their errors are not
    // independent, and at 0.02 a tie moved nothing (77140aa721: 9.1 cm with and without).
    public var loopSigma = 0.002
    public var arkitStep = 0.003         // m, ARKit's motion between two fitted frames ...
    public var arkitRelative = 0.02      // ... plus this share of the step
    public var arkitDeg = 0.06           // deg, its turn between them
    public var depthFloor = 0.01         // m, the LiDAR's distance to a tracked point ...
    public var depthRelative = 0.02      // ... plus this share of the distance
    public var depthHuber = 1.5          // in sigmas
    // A weight per frame from what the frame looks like (docs/OWN_VIO.md, "Per-frame weights in
    // the whole fit"); 0: off, every frame the same. 1: the pixel sigma of a frame times
    // sqrt(frameWeightBrightness / brightness); 2: times the larger of that and
    // sqrt(frameWeightCount / observations of the frame in the fit). Never under 1, at most
    // `frameWeightMost`. 3: per track instead, by its length in fitted frames: times the cube
    // root of length / 10, between 1 and 2. The numbers are read off the misfits the fit
    // leaves on six recordings. None of the three passed its test; see the section named above.
    public var frameWeight = 0
    public var frameWeightBrightness = 100.0   // mean image value (0-255) from which a frame counts in full
    public var frameWeightCount = 200.0        // observations in a fitted frame from which it counts in full
    public var frameWeightMost = 4.0
    public var frameWeightShuffle: UInt64 = 0  // for checks: not 0, the factors are dealt to the frames at random
    // Fewer observations of a long track (docs/OWN_VIO.md, "Every n-th observation of a long
    // track"): a point's misfit stays with it from one fitted frame to the next, so a long track
    // counts as more measurements than it is. With `trackEvery` n > 1, a track seen in at least
    // `trackEveryFrom` fitted frames goes in with every n-th observation and its last one. 0: all.
    // `trackEveryShuffle` (for checks): not 0, as many observations are left out, but drawn at
    // random from all tracks; every track keeps at least two.
    public var trackEvery = 0
    public var trackEveryFrom = 10
    public var trackEveryShuffle: UInt64 = 0
    // The readout time of the sensor and one term of radial lens distortion as two more unknowns
    // of the fit (docs/OWN_VIO.md, "Readout time and distortion from the fit itself"). Needs
    // `rowScale` in the input. Off: both stay 0 and the fit is what it was.
    public var estimateCamera = false
    public var trace = false             // a line per step
    // For checks (docs/OWN_VIO.md, "Per-frame weights"): the misfit of every observation after
    // the fit goes into this file, and what is known per fitted frame into <file>.frames.
    public var residualDump: URL?
    public var log: ((String) -> Void)?
    // Called before each round with the round (from 0) and the number of rounds; false stops the
    // fit, which then gives no result (`WholeFitResult.stopped`). For the pass's progress line
    // and its Stop button (5 Dec 2026); the fit itself does not depend on it.
    public var onRound: ((Int, Int) -> Bool)?

    public init() {}
}

/// What the fit reads. Frames are numbered 0..<count in time; an observation names its frame
/// and its track and where the point was seen, as (x - cx) / fx and (y - cy) / fy.
public struct WholeFitInput {
    public var time: [Double]                    // s, on the IMU's clock
    public var startR: [simd_double3x3]          // world <- camera
    public var startP: [simd_double3]
    public var focal: Double                     // px, to turn the misfit into pixels
    public var obsFrame: [Int32]
    public var obsTrack: [Int32]
    public var obsX: [Double]
    public var obsY: [Double]
    public var imuTime: [Double]
    public var gyro: [simd_double3]              // rad/s, camera axes
    public var accel: [simd_double3]             // m/s^2, camera axes
    public var frameSigma: [Double]?             // factor on pixelSigma per frame
    public var brightness: [Double]?             // per frame, mean image value 0-255 (`frameWeight`)
    public var ties: [WholeFitTie] = []          // what else is known about two frames: a place seen twice, ARKit's motion
    public var obsRange: [Double]?               // per observation: the LiDAR's distance camera to point [m]; not finite or <= 0: none
    // per frame: an observation at y (or x, `rowsAlongX`) is read this share of the readout time
    // after the middle of the picture: share = y * rowScale (focal length over the picture's height)
    public var rowScale: [Double]?
    public var rowsAlongX = false

    public init(time: [Double], startR: [simd_double3x3], startP: [simd_double3], focal: Double, obsFrame: [Int32], obsTrack: [Int32],
                obsX: [Double], obsY: [Double], imuTime: [Double], gyro: [simd_double3], accel: [simd_double3],
                frameSigma: [Double]? = nil, brightness: [Double]? = nil, ties: [WholeFitTie] = [], obsRange: [Double]? = nil,
                rowScale: [Double]? = nil, rowsAlongX: Bool = false) {
        self.time = time; self.startR = startR; self.startP = startP; self.focal = focal
        self.obsFrame = obsFrame; self.obsTrack = obsTrack; self.obsX = obsX; self.obsY = obsY
        self.imuTime = imuTime; self.gyro = gyro; self.accel = accel
        self.frameSigma = frameSigma; self.brightness = brightness; self.ties = ties; self.obsRange = obsRange
        self.rowScale = rowScale; self.rowsAlongX = rowsAlongX
    }
}

/// What the pass knows about a frame beyond its tracks.
public struct WholeFitFrameInfo {
    public var brightness: Float                 // mean image value, 0-255
    public var sharpness: Float                  // mean absolute difference of neighbouring pixels
}

/// Frame b as seen from frame a (a < b): where it is, in a's axes, and, if known, how it is
/// turned against a. Used for a place recognised on a second visit (position only) and for
/// ARKit's motion between neighbouring frames. Written in a's axes, it says nothing about
/// where a itself is, so it holds whatever the fit does to the path up to a.
public struct WholeFitTie {
    public var a: Int, b: Int
    public var position: simd_double3            // Ra' (pb - pa)
    public var positionSigma: Double             // m
    public var rotation: simd_double3x3?         // Ra' Rb
    public var rotationSigma = 0.0               // rad
    public var huber = 0.0                       // in sigmas; 0: counted in full however far off
}

public struct WholeFitResult {
    public var R: [simd_double3x3]               // world <- camera, world with up = +z
    public var p: [simd_double3]
    public var v: [simd_double3]
    public var accelBias: simd_double3
    public var gyroBias: simd_double3
    public var points: Int
    public var observations: Int
    public var depths = 0                        // observations that had a LiDAR distance
    public var pointID: [Int32] = []             // the tracks that got a point in the last round
    public var pointX: [simd_double3] = []
    public var levelling = matrix_identity_double3x3   // the fit's world <- the start's world
    public var seconds = 0.0
    public var readout: Double?                  // s, with `estimateCamera`
    public var k1: Double?
    public var misfitSigma = 0.0                 // px per image axis, from the median of the squared misfit after the fit
    public var misfitRms = 0.0                   // px per image axis, all observations
    public var pictureError = 0.0                // the pictures' part of the fit's error (Huber), per observation
    // with `residualDump`: per observation of the last round, frame, track, where it was seen and misfit [px from the centre], depth [m]
    public var residuals: [(frame: Int32, track: Int32, x: Double, y: Double, rx: Double, ry: Double, z: Double)] = []
    public var stopped = false                   // `onRound` asked to stop: the rest is not a result
}

private typealias D3 = simd_double3

// MARK: - Rotations

private func wfSkew(_ v: D3) -> M3 {
    M3(columns: (D3(0, v.z, -v.y), D3(-v.z, 0, v.x), D3(v.y, -v.x, 0)))
}

private func wfExp(_ w: D3) -> M3 {
    let th = simd_length(w), K = wfSkew(w)
    if th < 1e-8 { return matrix_identity_double3x3 + K }
    return matrix_identity_double3x3 + (sin(th) / th) * K + ((1 - cos(th)) / (th * th)) * (K * K)
}

private func wfLog(_ R: M3) -> D3 {
    let c = max(-1, min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2))
    let v = D3(R[1][2] - R[2][1], R[2][0] - R[0][2], R[0][1] - R[1][0])
    let th = acos(c)
    if th < 1e-7 { return 0.5 * v }
    return (th / (2 * sin(th))) * v
}

/// Right Jacobian of the rotation vector.
private func wfRightJacobian(_ w: D3) -> M3 {
    let th = simd_length(w), K = wfSkew(w)
    if th < 1e-6 { return matrix_identity_double3x3 - 0.5 * K }
    return matrix_identity_double3x3 - ((1 - cos(th)) / (th * th)) * K + ((th - sin(th)) / (th * th * th)) * (K * K)
}

// MARK: - The motion sensors between two frames

/// The IMU integrated from one frame to the next (Forster et al., 2017): the change of
/// orientation, velocity and position as seen from the first frame, how sure it is, and how
/// it changes with the bias.
private struct Preintegrated {
    public var dt = 0.0
    public var dR = matrix_identity_double3x3
    public var dv = D3(), dp = D3()
    public var jRg = M3(), jVg = M3(), jVa = M3(), jPg = M3(), jPa = M3()
    public var cov = [Double](repeating: 0, count: 81)      // order: rotation, velocity, position
    public var chol = [Double](repeating: 0, count: 81)     // lower factor of cov

    public mutating func add(gyro w: D3, accel a: D3, dt h: Double, gyroVar: Double, accelVar: Double) {
        let step = wfExp(w * h), Jr = wfRightJacobian(w * h), aS = wfSkew(a)
        let RaS = dR * aS
        // covariance: cov <- A cov A' + noise
        var A = [Double](repeating: 0, count: 81)
        let st = step.transpose
        for r in 0..<3 { for c in 0..<3 {
            A[r * 9 + c] = st[c][r]
            A[(3 + r) * 9 + c] = -RaS[c][r] * h
            A[(6 + r) * 9 + c] = -0.5 * RaS[c][r] * h * h
        } }
        for k in 0..<3 { A[(3 + k) * 9 + 3 + k] = 1; A[(6 + k) * 9 + 3 + k] = h; A[(6 + k) * 9 + 6 + k] = 1 }
        var AC = [Double](repeating: 0, count: 81), next = [Double](repeating: 0, count: 81)
        for r in 0..<9 { for k in 0..<9 { let a = A[r * 9 + k]; if a != 0 { for c in 0..<9 { AC[r * 9 + c] += a * cov[k * 9 + c] } } } }
        for r in 0..<9 { for k in 0..<9 { let a = AC[r * 9 + k]; if a != 0 { for c in 0..<9 { next[r * 9 + c] += a * A[c * 9 + k] } } } }
        // noise of one sample of length h: variance / h per axis, through Jr h and through dR h, dR h^2 / 2
        let JJ = Jr * Jr.transpose
        for r in 0..<3 { for c in 0..<3 { next[r * 9 + c] += JJ[c][r] * gyroVar * h } }
        // dR dR' = I
        for k in 0..<3 {
            next[(3 + k) * 9 + 3 + k] += accelVar * h
            next[(3 + k) * 9 + 6 + k] += 0.5 * accelVar * h * h
            next[(6 + k) * 9 + 3 + k] += 0.5 * accelVar * h * h
            next[(6 + k) * 9 + 6 + k] += 0.25 * accelVar * h * h * h + 1e-8 * h
        }
        cov = next
        // how the result changes with the bias (old values on the right)
        let nPa = jPa + jVa * h - (0.5 * h * h) * dR
        let nPg = jPg + jVg * h - (0.5 * h * h) * (RaS * jRg)
        let nVa = jVa - h * dR
        let nVg = jVg - h * (RaS * jRg)
        let nRg = st * jRg - h * Jr
        jPa = nPa; jPg = nPg; jVa = nVa; jVg = nVg; jRg = nRg
        // the measurement itself
        dp += dv * h + (0.5 * h * h) * (dR * a)
        dv += h * (dR * a)
        dR = dR * step
        dt += h
    }

    public mutating func finish() {
        chol = cov
        for i in 0..<9 {
            for j in 0...i {
                var s = chol[i * 9 + j]
                for k in 0..<j { s -= chol[i * 9 + k] * chol[j * 9 + k] }
                chol[i * 9 + j] = i == j ? sqrt(max(s, 1e-30)) : s / chol[j * 9 + j]
            }
            for j in (i + 1)..<9 where j < 9 { chol[i * 9 + j] = 0 }
        }
    }
}

// MARK: - The band matrix

/// Symmetric matrix of which row i holds the columns first[i]...i; Cholesky in place.
private final class Skyline {
    public let n: Int
    public let first: UnsafeMutablePointer<Int>
    public let offset: UnsafeMutablePointer<Int>
    public let data: UnsafeMutablePointer<Double>
    public let count: Int

    public init(first f: [Int]) {
        n = f.count
        first = .allocate(capacity: n)
        offset = .allocate(capacity: n)
        var total = 0
        for i in 0..<n { first[i] = f[i]; offset[i] = total - f[i]; total += i - f[i] + 1 }
        count = total
        data = .allocate(capacity: total)
    }

    deinit { first.deallocate(); offset.deallocate(); data.deallocate() }

    public func zero() { data.update(repeating: 0, count: count) }

    /// Where entry (i, j) lies, for first[i] <= j <= i.
    @inline(__always) public func at(_ i: Int, _ j: Int) -> UnsafeMutablePointer<Double> { data + offset[i] + j }

    public func factor() -> Bool {
        for i in 0..<n {
            let fi = first[i], row = data + offset[i]
            for j in fi...i {
                let fj = first[j], start = max(fi, fj)
                var s = 0.0
                if j > start { vDSP_dotprD(row + start, 1, data + offset[j] + start, 1, &s, vDSP_Length(j - start)) }
                let v = row[j] - s
                if j < i { row[j] = v / data[offset[j] + j] } else {
                    if !(v > 0) { return false }
                    row[j] = sqrt(v)
                }
            }
        }
        return true
    }

    /// Solves with the factor; b is replaced by the solution.
    public func solve(_ b: UnsafeMutablePointer<Double>) {
        for i in 0..<n {
            let fi = first[i], row = data + offset[i]
            var s = 0.0
            if i > fi { vDSP_dotprD(row + fi, 1, b + fi, 1, &s, vDSP_Length(i - fi)) }
            b[i] = (b[i] - s) / row[i]
        }
        var i = n - 1
        while i >= 0 {
            let fi = first[i], row = data + offset[i]
            b[i] /= row[i]
            if i > fi {
                var m = -b[i]
                vDSP_vsmaD(row + fi, 1, &m, b + fi, 1, b + fi, 1, vDSP_Length(i - fi))
            }
            i -= 1
        }
    }
}

// MARK: - The fit

private struct State {
    public var R: [M3], p: [D3], v: [D3]
    public var ba = D3(), bg = D3()
    public var cam = SIMD2<Double>()           // readout time [ms] and k1 [hundredths]; 0 unless they are estimated
    public var X: [D3] = []
}

private final class Problem {
    public let cfg: WholeFitConfig
    public let n: Int
    public let focal: Double
    public let g: D3
    // observations, grouped by point: point k has obs start[k]..<start[k+1], frames rising
    public var start: [Int] = [0]
    public var oFrame: [Int] = [], oX: [Double] = [], oY: [Double] = [], oInvSigma: [Double] = []
    public var oRange: [Double] = []           // metres from the camera, 0 where the LiDAR says nothing
    // with `camera`: what a millisecond of readout time and a hundredth of k1 move the observation by
    public var camera = false
    public var oReadout: [SIMD2<Double>] = [], oK1: [SIMD2<Double>] = []
    public var pre: [Preintegrated] = []
    public var ties: [WholeFitTie] = []
    public var ba0 = D3(), bg0 = D3()          // the bias the IMU was integrated with
    public var priorR = matrix_identity_double3x3, priorP = D3()
    public var matrix: Skyline!
    public var rhs: UnsafeMutablePointer<Double>!
    public var diag: [Double] = []
    public var grad: [Double] = []            // J'r of the frames and the bias, before the points are eliminated
    public var predicted = 0.0                // by how much the last trial step should lower the cost
    private var lastScale = 0.0        // of the observation linearised last: weight x focal / sigma
    public var size: Int { 9 * n + 8 }

    public init(cfg: WholeFitConfig, n: Int, focal: Double) {
        self.cfg = cfg; self.n = n; self.focal = focal; g = D3(0, 0, -cfg.gravity)
    }

    deinit { rhs?.deallocate() }

    /// The band: a frame meets the one before it (IMU) and every frame a track connects it with.
    public func shape() {
        var reach = (0..<n).map { max($0 - 1, 0) }
        for k in 0..<(start.count - 1) {
            let a = oFrame[start[k]]
            for o in start[k]..<start[k + 1] { reach[oFrame[o]] = min(reach[oFrame[o]], a) }
        }
        for tie in ties { reach[tie.b] = min(reach[tie.b], tie.a) }
        var first = [Int](repeating: 0, count: size)
        for f in 0..<n { for c in 0..<9 { first[9 * f + c] = 9 * reach[f] } }
        matrix = Skyline(first: first)
        rhs?.deallocate()
        rhs = .allocate(capacity: size)
        diag = [Double](repeating: 0, count: size)
        grad = diag
    }

    // The IMU between frame i and i + 1, in sigmas (9 numbers into out).
    @inline(__always)
    public func imuResidual(_ k: Int, _ Ri: M3, _ pi: D3, _ vi: D3, _ Rj: M3, _ pj: D3, _ vj: D3, _ ba: D3, _ bg: D3,
                     _ out: UnsafeMutablePointer<Double>) {
        let m = pre[k], dba = ba - ba0, dbg = bg - bg0, T = m.dt, Rt = Ri.transpose
        let rR = wfLog((m.dR * wfExp(m.jRg * dbg)).transpose * (Rt * Rj))
        let rV = Rt * (vj - vi - g * T) - (m.dv + m.jVg * dbg + m.jVa * dba)
        let rP = Rt * (pj - pi - vi * T - (0.5 * T * T) * g) - (m.dp + m.jPg * dbg + m.jPa * dba)
        let r = [rR.x, rR.y, rR.z, rV.x, rV.y, rV.z, rP.x, rP.y, rP.z]
        m.chol.withUnsafeBufferPointer { L in
            for i in 0..<9 {
                var s = r[i]
                for j in 0..<i { s -= L[i * 9 + j] * out[j] }
                out[i] = s / L[i * 9 + i]
            }
        }
    }

    /// One observation: misfit in sigmas and its robust weight; false if the point is behind the camera.
    @inline(__always)
    public func project(_ o: Int, _ s: State, _ X: D3) -> (pc: D3, r0: Double, r1: Double, ok: Bool) {
        let f = oFrame[o]
        let pc = s.R[f].transpose * (X - s.p[f])
        if pc.z < 0.02 { return (pc, 0, 0, false) }
        let a = focal * oInvSigma[o]
        if camera {
            let seen = SIMD2(oX[o], oY[o]) + s.cam.x * oReadout[o] + s.cam.y * oK1[o]
            return (pc, a * (pc.x / pc.z - seen.x), a * (pc.y / pc.z - seen.y), true)
        }
        return (pc, a * (pc.x / pc.z - oX[o]), a * (pc.y / pc.z - oY[o]), true)
    }

    /// A tie in sigmas: position (3) and, if it has one, rotation (3 more). Returns how many.
    @inline(__always)
    public func tieResidual(_ tie: WholeFitTie, _ Ra: M3, _ pa: D3, _ Rb: M3, _ pb: D3, _ out: UnsafeMutablePointer<Double>) -> Int {
        let d = (Ra.transpose * (pb - pa) - tie.position) / tie.positionSigma
        out[0] = d.x; out[1] = d.y; out[2] = d.z
        guard let rot = tie.rotation else { return 3 }
        let e = wfLog(rot.transpose * (Ra.transpose * Rb)) / tie.rotationSigma
        out[3] = e.x; out[4] = e.y; out[5] = e.z
        return 6
    }

    public func priorResidual(_ s: State) -> [Double] {
        let e = priorR * wfLog(priorR.transpose * s.R[0]), d = s.p[0] - priorP
        return [e.x / 0.3, e.y / 0.3, e.z / 1e-4, d.x / 1e-4, d.y / 1e-4, d.z / 1e-4,
                s.ba.x / cfg.accelBiasSigma, s.ba.y / cfg.accelBiasSigma, s.ba.z / cfg.accelBiasSigma,
                s.bg.x / cfg.gyroBiasSigma, s.bg.y / cfg.gyroBiasSigma, s.bg.z / cfg.gyroBiasSigma]
    }

    /// Half the sum of squares (Huber for the pictures); second value: the IMU's part.
    public func cost(_ s: State) -> (Double, Double) {
        let k = cfg.huber
        var c = 0.0
        for q in 0..<(start.count - 1) {
            let X = s.X[q]
            for o in start[q]..<start[q + 1] {
                let m = project(o, s, X)
                let e = m.ok ? (m.r0 * m.r0 + m.r1 * m.r1).squareRoot() : 100
                c += e <= k ? 0.5 * e * e : k * e - 0.5 * k * k
                if m.ok && oRange[o] > 0 {
                    let d = abs(simd_length(X - s.p[oFrame[o]]) - oRange[o]) / (cfg.depthFloor + cfg.depthRelative * oRange[o])
                    c += d <= cfg.depthHuber ? 0.5 * d * d : cfg.depthHuber * d - 0.5 * cfg.depthHuber * cfg.depthHuber
                }
            }
        }
        var imu = 0.0
        var r = [Double](repeating: 0, count: 9)
        for i in 0..<(n - 1) {
            r.withUnsafeMutableBufferPointer { imuResidual(i, s.R[i], s.p[i], s.v[i], s.R[i + 1], s.p[i + 1], s.v[i + 1], s.ba, s.bg, $0.baseAddress!) }
            for x in r { imu += 0.5 * x * x }
        }
        for x in priorResidual(s) { c += 0.5 * x * x }
        var six = [Double](repeating: 0, count: 6)
        for tie in ties {
            let rows = six.withUnsafeMutableBufferPointer { tieResidual(tie, s.R[tie.a], s.p[tie.a], s.R[tie.b], s.p[tie.b], $0.baseAddress!) }
            var e = 0.0
            for q in 0..<rows { e += six[q] * six[q] }
            e = e.squareRoot()
            c += tie.huber <= 0 || e <= tie.huber ? 0.5 * e * e : tie.huber * e - 0.5 * tie.huber * tie.huber
        }
        return (c + imu, imu)
    }

    /// Adds J'J and J'r of a block of rows whose columns are the global indices `cols` (rising).
    @inline(__always)
    public func addRows(_ J: UnsafePointer<Double>, _ r: UnsafePointer<Double>, rows: Int, cols: [Int]) {
        let m = cols.count
        for a in 0..<m {
            var gsum = 0.0
            for q in 0..<rows { gsum += J[q * m + a] * r[q] }
            rhs[cols[a]] += gsum
            grad[cols[a]] += gsum
            for b in 0...a {
                var h = 0.0
                for q in 0..<rows { h += J[q * m + a] * J[q * m + b] }
                matrix.at(cols[a], cols[b]).pointee += h
                if a == b { diag[cols[a]] += h }
            }
        }
    }

    /// Everything but the pictures: IMU and priors, with the IMU's derivatives by differences.
    public func addInertial(_ s: State) {
        let eps = 1e-6
        var J = [Double](repeating: 0, count: 9 * 24)
        var r0 = [Double](repeating: 0, count: 9), rp = r0, rm = r0
        for i in 0..<(n - 1) {
            let j = i + 1
            func eval(_ c: Int, _ h: Double, _ out: inout [Double]) {
                var Ri = s.R[i], pi = s.p[i], vi = s.v[i], Rj = s.R[j], pj = s.p[j], vj = s.v[j], ba = s.ba, bg = s.bg
                var d = D3(); if c >= 0 { d[c % 3] = h }
                switch c / 3 {
                case 0 where c >= 0: Ri = Ri * wfExp(d)
                case 1: pi += d
                case 2: vi += d
                case 3: Rj = Rj * wfExp(d)
                case 4: pj += d
                case 5: vj += d
                case 6: ba += d
                case 7: bg += d
                default: break
                }
                out.withUnsafeMutableBufferPointer { imuResidual(i, Ri, pi, vi, Rj, pj, vj, ba, bg, $0.baseAddress!) }
            }
            eval(-1, 0, &r0)
            for c in 0..<24 {
                eval(c, eps, &rp); eval(c, -eps, &rm)
                for q in 0..<9 { J[q * 24 + c] = (rp[q] - rm[q]) / (2 * eps) }
            }
            let cols = (0..<9).map { 9 * i + $0 } + (0..<9).map { 9 * j + $0 } + (0..<6).map { 9 * n + $0 }
            addRows(J, r0, rows: 9, cols: cols)
        }
        // ties between two frames, derivatives by differences, with the robust weight
        var Jt = [Double](repeating: 0, count: 6 * 12)
        var t0 = [Double](repeating: 0, count: 6), tp = t0, tm = t0
        for tie in ties {
            func eval(_ c: Int, _ h: Double, _ out: inout [Double]) -> Int {
                var Ra = s.R[tie.a], pa = s.p[tie.a], Rb = s.R[tie.b], pb = s.p[tie.b]
                var d = D3(); if c >= 0 { d[c % 3] = h }
                switch c / 3 {
                case 0 where c >= 0: Ra = Ra * wfExp(d)
                case 1: pa += d
                case 2: Rb = Rb * wfExp(d)
                case 3: pb += d
                default: break
                }
                return out.withUnsafeMutableBufferPointer { tieResidual(tie, Ra, pa, Rb, pb, $0.baseAddress!) }
            }
            let rows = eval(-1, 0, &t0)
            var e = 0.0
            for q in 0..<rows { e += t0[q] * t0[q] }
            e = e.squareRoot()
            let w = tie.huber <= 0 || e <= tie.huber ? 1.0 : (tie.huber / e).squareRoot()
            for c in 0..<12 {
                _ = eval(c, eps, &tp); _ = eval(c, -eps, &tm)
                for q in 0..<rows { Jt[q * 12 + c] = w * (tp[q] - tm[q]) / (2 * eps) }
            }
            for q in 0..<rows { t0[q] *= w }
            let cols = (0..<6).map { 9 * tie.a + $0 } + (0..<6).map { 9 * tie.b + $0 }
            addRows(Jt, t0, rows: rows, cols: cols)
        }
        // priors: first pose (heading and position held, tilt free), bias near zero
        let r = priorResidual(s)
        var Jp = [Double](repeating: 0, count: 6 * 6)
        let sig = [0.3, 0.3, 1e-4]
        for a in 0..<3 { for b in 0..<3 { Jp[a * 6 + b] = priorR[b][a] / sig[a] } ; Jp[(3 + a) * 6 + 3 + a] = 1 / 1e-4 }
        addRows(Jp, r, rows: 6, cols: Array(0..<6))
        var Jb = [Double](repeating: 0, count: 36)
        for a in 0..<3 { Jb[a * 6 + a] = 1 / cfg.accelBiasSigma; Jb[(3 + a) * 6 + 3 + a] = 1 / cfg.gyroBiasSigma }
        Array(r[6...]).withUnsafeBufferPointer { addRows(Jb, $0.baseAddress!, rows: 6, cols: (0..<6).map { 9 * n + $0 }) }
    }

    /// Derivatives of one observation, weighted: rows c0, c1 over the frame's rotation and position,
    /// rows l0, l1 over the point.
    @inline(__always)
    public func linearise(_ o: Int, _ s: State, _ X: D3,
                   _ c0: inout (D3, D3), _ c1: inout (D3, D3), _ l0: inout D3, _ l1: inout D3, _ r: inout (Double, Double)) -> Bool {
        let m = project(o, s, X)
        if !m.ok { return false }
        let e = (m.r0 * m.r0 + m.r1 * m.r1).squareRoot()
        let w = e <= cfg.huber ? 1.0 : (cfg.huber / e).squareRoot()
        let a = w * focal * oInvSigma[o] / m.pc.z
        let j0 = D3(a, 0, -a * m.pc.x / m.pc.z), j1 = D3(0, a, -a * m.pc.y / m.pc.z)
        let R = s.R[oFrame[o]]
        l0 = R * j0; l1 = R * j1
        c0 = (simd_cross(j0, m.pc), -l0); c1 = (simd_cross(j1, m.pc), -l1)
        r = (w * m.r0, w * m.r1)
        lastScale = a * m.pc.z
        return true
    }

    /// The pictures, with the points eliminated. With `step` given (the frames' step), returns
    /// the points' step instead of building anything.
    public func addPictures(_ s: State, lambda: Double, step: UnsafePointer<Double>?) -> [D3] {
        var out: [D3] = step == nil ? [] : [D3](repeating: D3(), count: s.X.count)
        var W = [Double](), frames = [Int]()       // per observation of the point: Jc' Jl (6 x 3)
        var c0 = (D3(), D3()), c1 = (D3(), D3()), l0 = D3(), l1 = D3(), r = (0.0, 0.0)
        for q in 0..<(start.count - 1) {
            let X = s.X[q]
            var H = M3(), gl = D3()
            var Wg = (D3(), D3())                  // the camera's two unknowns against the point
            let G = 9 * n + 6
            W.removeAll(keepingCapacity: true); frames.removeAll(keepingCapacity: true)
            for o in start[q]..<start[q + 1] {
                if !linearise(o, s, X, &c0, &c1, &l0, &l1, &r) { continue }
                let f = oFrame[o], base = 9 * f
                H += M3(columns: (l0 * l0.x + l1 * l1.x, l0 * l0.y + l1 * l1.y, l0 * l0.z + l1 * l1.z))
                gl += l0 * r.0 + l1 * r.1
                let a0 = [c0.0.x, c0.0.y, c0.0.z, c0.1.x, c0.1.y, c0.1.z], a1 = [c1.0.x, c1.0.y, c1.0.z, c1.1.x, c1.1.y, c1.1.z]
                // the LiDAR's distance to the point, a third row: it does not depend on how the camera is turned
                var a2 = [0.0, 0, 0, 0, 0, 0], l2 = D3(), r2 = 0.0
                if oRange[o] > 0 {
                    let d = X - s.p[f], length = simd_length(d), inv = 1 / (cfg.depthFloor + cfg.depthRelative * oRange[o])
                    let e = (length - oRange[o]) * inv
                    let w = abs(e) <= cfg.depthHuber ? 1.0 : (cfg.depthHuber / abs(e)).squareRoot()
                    l2 = d * (w * inv / max(length, 1e-9)); r2 = w * e
                    a2[3] = -l2.x; a2[4] = -l2.y; a2[5] = -l2.z
                    H += M3(columns: (l2 * l2.x, l2 * l2.y, l2 * l2.z))
                    gl += l2 * r2
                }
                for i in 0..<6 { for k in 0..<3 { W.append(a0[i] * l0[k] + a1[i] * l1[k] + a2[i] * l2[k]) } }
                frames.append(f)
                if camera {
                    // rows of the two picture misfits against readout time and k1
                    let g0 = SIMD2(oReadout[o].x, oK1[o].x) * -lastScale, g1 = SIMD2(oReadout[o].y, oK1[o].y) * -lastScale
                    Wg.0 += l0 * g0.x + l1 * g1.x; Wg.1 += l0 * g0.y + l1 * g1.y
                    if step == nil {
                        for i in 0..<2 {
                            let e = g0[i] * r.0 + g1[i] * r.1
                            rhs[G + i] += e; grad[G + i] += e
                            diag[G + i] += g0[i] * g0[i] + g1[i] * g1[i]
                            for k in 0...i { matrix.at(G + i, G + k).pointee += g0[i] * g0[k] + g1[i] * g1[k] }
                            let row = matrix.at(G + i, base)
                            for k in 0..<6 { row[k] += g0[i] * a0[k] + g1[i] * a1[k] }
                        }
                    }
                }
                if step == nil {
                    for i in 0..<6 {
                        rhs[base + i] += a0[i] * r.0 + a1[i] * r.1 + a2[i] * r2
                        grad[base + i] += a0[i] * r.0 + a1[i] * r.1 + a2[i] * r2
                        let row = matrix.at(base + i, base)
                        for k in 0...i { row[k] += a0[i] * a0[k] + a1[i] * a1[k] + a2[i] * a2[k] }
                        diag[base + i] += a0[i] * a0[i] + a1[i] * a1[i] + a2[i] * a2[i]
                    }
                }
            }
            if frames.isEmpty { continue }
            let own = D3(max(H[0][0], 1e-9), max(H[1][1], 1e-9), max(H[2][2], 1e-9))
            for k in 0..<3 { H[k][k] += lambda * own[k] }
            let Hi = H.inverse
            if let step = step {
                // the point's step: -Hi (gl + sum of W' step of its frames)
                var t = gl
                for (m, f) in frames.enumerated() {
                    for i in 0..<6 { let d = step[9 * f + i]; for k in 0..<3 { t[k] += W[m * 18 + i * 3 + k] * d } }
                }
                if camera { t += Wg.0 * step[G] + Wg.1 * step[G + 1] }
                out[q] = -(Hi * t)
                predicted += 0.5 * simd_dot(out[q], lambda * own * out[q] - gl)
                continue
            }
            if camera {
                let y = (Hi.transpose * Wg.0, Hi.transpose * Wg.1)     // rows Wg Hi
                let ys = [y.0, y.1], ws = [Wg.0, Wg.1]
                for i in 0..<2 {
                    rhs[G + i] -= simd_dot(ys[i], gl)
                    for k in 0...i { matrix.at(G + i, G + k).pointee -= simd_dot(ys[i], ws[k]) }
                    for (m, f) in frames.enumerated() {
                        let row = matrix.at(G + i, 9 * f)
                        for k in 0..<6 { row[k] -= ys[i].x * W[m * 18 + k * 3] + ys[i].y * W[m * 18 + k * 3 + 1] + ys[i].z * W[m * 18 + k * 3 + 2] }
                    }
                }
            }
            // Y = W Hi for every observation; then the frames lose Y gl and Y W'
            var Y = [Double](repeating: 0, count: W.count)
            for m in 0..<frames.count { for i in 0..<6 {
                let w = D3(W[m * 18 + i * 3], W[m * 18 + i * 3 + 1], W[m * 18 + i * 3 + 2])
                let y = Hi.transpose * w        // row vector w' Hi
                Y[m * 18 + i * 3] = y.x; Y[m * 18 + i * 3 + 1] = y.y; Y[m * 18 + i * 3 + 2] = y.z
            } }
            W.withUnsafeBufferPointer { Wp in Y.withUnsafeBufferPointer { Yp in
                for a in 0..<frames.count {
                    let fa = 9 * frames[a]
                    for i in 0..<6 {
                        let y0 = Yp[a * 18 + i * 3], y1 = Yp[a * 18 + i * 3 + 1], y2 = Yp[a * 18 + i * 3 + 2]
                        rhs[fa + i] -= y0 * gl.x + y1 * gl.y + y2 * gl.z
                        for b in 0...a {
                            let row = matrix.at(fa + i, 9 * frames[b])
                            let last = a == b ? i : 5
                            let w = Wp.baseAddress! + b * 18
                            for k in 0...last { row[k] -= y0 * w[k * 3] + y1 * w[k * 3 + 1] + y2 * w[k * 3 + 2] }
                        }
                    }
                }
            } }
        }
        return out
    }

    /// One trial step with the given damping: the state it leads to, or nil if the system cannot be solved.
    public func trial(_ s: State, lambda: Double) -> State? {
        matrix.zero()
        rhs.update(repeating: 0, count: size)
        for i in 0..<size { diag[i] = 0; grad[i] = 0 }
        addInertial(s)
        _ = addPictures(s, lambda: lambda, step: nil)
        if !camera { for i in 0..<2 { matrix.at(9 * n + 6 + i, 9 * n + 6 + i).pointee = 1 } }
        for i in 0..<size { matrix.at(i, i).pointee += lambda * max(diag[i], 1e-9) }
        if !matrix.factor() { return nil }
        for i in 0..<size { rhs[i] = -rhs[i] }
        matrix.solve(rhs)
        predicted = 0
        for i in 0..<size { predicted += 0.5 * rhs[i] * (lambda * max(diag[i], 1e-9) * rhs[i] - grad[i]) }
        let dX = addPictures(s, lambda: lambda, step: rhs)
        var t = s
        for f in 0..<n {
            let b = 9 * f
            t.R[f] = s.R[f] * wfExp(D3(rhs[b], rhs[b + 1], rhs[b + 2]))
            t.p[f] += D3(rhs[b + 3], rhs[b + 4], rhs[b + 5])
            t.v[f] += D3(rhs[b + 6], rhs[b + 7], rhs[b + 8])
        }
        let b = 9 * n
        t.ba += D3(rhs[b], rhs[b + 1], rhs[b + 2])
        t.bg += D3(rhs[b + 3], rhs[b + 4], rhs[b + 5])
        if camera { t.cam += SIMD2(rhs[b + 6], rhs[b + 7]) }
        for q in 0..<t.X.count { t.X[q] += dX[q] }
        for f in 0..<n where !(t.p[f].x.isFinite && t.R[f][0].x.isFinite) { return nil }
        return t
    }
}

/// Turns the world so that up is +z: the mean of the accelerometer in the world points up.
private func wfLevel(_ R: inout [M3], _ p: inout [D3], time t: [Double], accelAt: (Double) -> D3) {
    let n = t.count
    func gradient(_ x: [D3]) -> [D3] {
        (0..<n).map { i in
            let a = max(i - 1, 0), b = min(i + 1, n - 1)
            return (x[b] - x[a]) / max(t[b] - t[a], 1e-9)
        }
    }
    let acc = gradient(gradient(p))
    var up = D3()
    for i in 0..<n { up += R[i] * accelAt(t[i]) - simd_clamp(acc[i], D3(repeating: -3), D3(repeating: 3)) }
    up = simd_normalize(up)
    let axis = simd_cross(up, D3(0, 0, 1)), s = simd_length(axis)
    if s < 1e-9 { return }
    let Q = wfExp(axis / s * atan2(s, up.z))
    for i in 0..<n { R[i] = Q * R[i]; p[i] = Q * p[i] }
}

/// The IMU between the times a and b: each piece between two samples with the mean of the two.
private func wfPreintegrate(_ input: WholeFitInput, from a: Double, to b: Double, ba: D3, bg: D3,
                          gyroVar: Double, accelVar: Double) -> Preintegrated {
    var m = Preintegrated()
    let ti = input.imuTime, count = ti.count
    var lo = 0, hi = count                      // last sample at or before a
    while lo < hi { let mid = (lo + hi) / 2; if ti[mid] <= a { lo = mid + 1 } else { hi = mid } }
    var k = max(lo - 1, 0), now = a
    while now < b - 1e-9 {
        if k >= count - 1 {
            m.add(gyro: input.gyro[count - 1] - bg, accel: input.accel[count - 1] - ba, dt: b - now, gyroVar: gyroVar, accelVar: accelVar)
            break
        }
        let next = min(ti[k + 1], b)
        if next > now {
            m.add(gyro: 0.5 * (input.gyro[k] + input.gyro[k + 1]) - bg, accel: 0.5 * (input.accel[k] + input.accel[k + 1]) - ba,
                  dt: next - now, gyroVar: gyroVar, accelVar: accelVar)
            now = next
        }
        k += 1
    }
    m.finish()
    return m
}

public func wholeFit(_ input: WholeFitInput, config cfg: WholeFitConfig = WholeFitConfig()) -> WholeFitResult {
    let n = input.time.count, t = input.time
    let began = Date()
    var s = State(R: input.startR, p: input.startP, v: [])
    func accelAt(_ q: Double) -> D3 {
        let ti = input.imuTime
        var lo = 0, hi = ti.count
        while lo < hi { let mid = (lo + hi) / 2; if ti[mid] <= q { lo = mid + 1 } else { hi = mid } }
        if lo == 0 { return input.accel[0] }
        if lo >= ti.count { return input.accel[ti.count - 1] }
        let w = (q - ti[lo - 1]) / max(ti[lo] - ti[lo - 1], 1e-12)
        return input.accel[lo - 1] * (1 - w) + input.accel[lo] * w
    }
    wfLevel(&s.R, &s.p, time: t, accelAt: accelAt)
    let levelling = s.R[0] * input.startR[0].transpose
    s.v = (0..<n).map { i in
        let a = max(i - 1, 0), b = min(i + 1, n - 1)
        return (s.p[b] - s.p[a]) / max(t[b] - t[a], 1e-9)
    }

    // observations by track, frames rising
    var byTrack: [Int32: [Int]] = [:]
    for o in 0..<input.obsFrame.count { byTrack[input.obsTrack[o], default: []].append(o) }
    let tracks = byTrack.keys.sorted().map { id in byTrack[id]!.sorted { input.obsFrame[$0] < input.obsFrame[$1] } }
        .filter { $0.count >= cfg.minLength }
    var pointID: [Int32] = []
    var gaps: [Double] = []
    for i in 1..<min(input.imuTime.count, 2000) { gaps.append(input.imuTime[i] - input.imuTime[i - 1]) }
    let rate = 1 / gaps.sorted()[gaps.count / 2]
    let cosLimit = cos(cfg.minParallaxDeg * .pi / 180)
    var points = 0, used = 0, depths = 0
    var lastProblem: Problem?
    // per observation, what a second of readout time moves it by: its share of the readout
    // times the image motion from the camera's turning, by the gyro around the frame's time
    let camera = cfg.estimateCamera && input.rowScale?.count == n
    var perReadout: [SIMD2<Double>] = []
    if camera {
        var turn = [D3](repeating: D3(), count: n)
        var i0 = 0
        for f in 0..<n {
            while i0 < input.imuTime.count && input.imuTime[i0] < t[f] - 0.008 { i0 += 1 }
            var sum = D3(), count = 0, i = i0
            while i < input.imuTime.count && input.imuTime[i] <= t[f] + 0.008 { sum += input.gyro[i]; count += 1; i += 1 }
            if count > 0 { turn[f] = sum / Double(count) }
        }
        perReadout = (0..<input.obsFrame.count).map { o in
            let f = Int(input.obsFrame[o]), x = input.obsX[o], y = input.obsY[o]
            let d = simd_cross(turn[f], D3(x, y, 1))
            return SIMD2(d.x - x * d.z, d.y - y * d.z) * ((input.rowsAlongX ? x : y) * input.rowScale![f])
        }
    }

    var stopped = false
    for round in 0..<cfg.rounds {
        if let report = cfg.onRound, !report(round, cfg.rounds) { stopped = true; break }
        let f = round < cfg.loosen.count ? cfg.loosen[round] : 1
        let pr = Problem(cfg: cfg, n: n, focal: input.focal)
        pr.camera = camera
        pr.ba0 = s.ba; pr.bg0 = s.bg
        pr.pre = (0..<(n - 1)).map {
            wfPreintegrate(input, from: t[$0], to: t[$0 + 1], ba: s.ba, bg: s.bg,
                         gyroVar: pow(f * cfg.gyroSigma, 2) / rate, accelVar: pow(f * cfg.accelSigma, 2) / rate)
        }
        pr.priorR = s.R[0]; pr.priorP = s.p[0]
        pr.ties = input.ties.filter { $0.a >= 0 && $0.a < $0.b && $0.b < n && $0.positionSigma > 0 }

        // the tracks that get a point, from the poses as they are
        s.X.removeAll(); pointID.removeAll()
        for obs in tracks {
            let rays = obs.map { o -> D3 in s.R[Int(input.obsFrame[o])] * simd_normalize(D3(input.obsX[o], input.obsY[o], 1)) }
            var least = 1.0
            for a in 0..<rays.count { for b in 0..<a { least = min(least, simd_dot(rays[a], rays[b])) } }
            if least > cosLimit { continue }
            var A = M3(), rhs = D3()
            for (m, o) in obs.enumerated() {
                let d = rays[m], c = s.p[Int(input.obsFrame[o])]
                let P = matrix_identity_double3x3 - M3(columns: (d * d.x, d * d.y, d * d.z))
                A += P; rhs += P * c
            }
            if abs(A.determinant) < 1e-12 { continue }
            let X = A.inverse * rhs
            var errs: [Double] = [], behind = false
            for o in obs {
                let fr = Int(input.obsFrame[o])
                let pc = s.R[fr].transpose * (X - s.p[fr])
                if pc.z <= 0.05 { behind = true; break }
                errs.append(simd_length(SIMD2(pc.x / pc.z - input.obsX[o], pc.y / pc.z - input.obsY[o])) * input.focal)
            }
            if behind { continue }
            errs.sort()
            let median = errs.count % 2 == 1 ? errs[errs.count / 2] : 0.5 * (errs[errs.count / 2 - 1] + errs[errs.count / 2])
            if median > cfg.maxStartPx { continue }
            s.X.append(X); pointID.append(input.obsTrack[obs[0]])
            for (m, o) in obs.enumerated() {
                if cfg.trackEvery > 1 && cfg.trackEveryShuffle == 0 && obs.count >= cfg.trackEveryFrom
                    && m % cfg.trackEvery != 0 && m != obs.count - 1 { continue }
                let fr = Int(input.obsFrame[o])
                pr.oFrame.append(fr); pr.oX.append(input.obsX[o]); pr.oY.append(input.obsY[o])
                if camera {
                    let x = input.obsX[o], y = input.obsY[o], r2 = x * x + y * y
                    pr.oReadout.append(perReadout[o] * 0.001); pr.oK1.append(SIMD2(-x * r2, -y * r2) * 0.01)
                }
                pr.oInvSigma.append(1 / (cfg.pixelSigma * (input.frameSigma?[fr] ?? 1)))
                let range = input.obsRange?[o] ?? 0
                pr.oRange.append(range.isFinite && range > 0 ? range : 0)
            }
            pr.start.append(pr.oFrame.count)
        }
        points = s.X.count
        if cfg.trackEvery > 1 && cfg.trackEveryShuffle != 0 {
            // the null: as many observations left out as the rule would leave out, drawn from all
            var leave = 0
            for q in 0..<points {
                let c = pr.start[q + 1] - pr.start[q]
                if c >= cfg.trackEveryFrom { leave += c - ((c - 1) / cfg.trackEvery + 1 + ((c - 1) % cfg.trackEvery != 0 ? 1 : 0)) }
            }
            var order = Array(0..<pr.oFrame.count)
            var state = cfg.trackEveryShuffle &* 0x9E3779B97F4A7C15 | 1
            for i in stride(from: order.count - 1, to: 0, by: -1) {
                state = state &* 6364136223846793005 &+ 1442695040888963407
                order.swapAt(i, Int((state >> 33) % UInt64(i + 1)))
            }
            var trackOf = [Int](repeating: 0, count: pr.oFrame.count)
            var left = [Int](repeating: 0, count: points)
            for q in 0..<points { left[q] = pr.start[q + 1] - pr.start[q]; for o in pr.start[q]..<pr.start[q + 1] { trackOf[o] = q } }
            var out = [Bool](repeating: false, count: pr.oFrame.count)
            for o in order where leave > 0 && left[trackOf[o]] > 2 { out[o] = true; left[trackOf[o]] -= 1; leave -= 1 }
            var oFrame: [Int] = [], oX: [Double] = [], oY: [Double] = [], oInv: [Double] = [], oRange: [Double] = [], start = [0]
            var oReadout: [SIMD2<Double>] = [], oK1: [SIMD2<Double>] = []
            for q in 0..<points {
                for o in pr.start[q]..<pr.start[q + 1] where !out[o] {
                    oFrame.append(pr.oFrame[o]); oX.append(pr.oX[o]); oY.append(pr.oY[o]); oInv.append(pr.oInvSigma[o]); oRange.append(pr.oRange[o])
                    if camera { oReadout.append(pr.oReadout[o]); oK1.append(pr.oK1[o]) }
                }
                start.append(oFrame.count)
            }
            pr.oFrame = oFrame; pr.oX = oX; pr.oY = oY; pr.oInvSigma = oInv; pr.oRange = oRange; pr.start = start; pr.oReadout = oReadout; pr.oK1 = oK1
        }
        used = pr.oFrame.count
        if cfg.frameWeight == 3 {
            var factor = (0..<points).map { q in min(max(cbrt(Double(pr.start[q + 1] - pr.start[q]) / 10), 1), 2) }
            if cfg.frameWeightShuffle != 0 {
                var state = cfg.frameWeightShuffle &* 0x9E3779B97F4A7C15 | 1
                for i in stride(from: points - 1, to: 0, by: -1) {
                    state = state &* 6364136223846793005 &+ 1442695040888963407
                    factor.swapAt(i, Int((state >> 33) % UInt64(i + 1)))
                }
            }
            for q in 0..<points { for o in pr.start[q]..<pr.start[q + 1] { pr.oInvSigma[o] /= factor[q] } }
        } else if cfg.frameWeight > 0, let bright = input.brightness, bright.count == n {
            var count = [Double](repeating: 0, count: n)
            for f in pr.oFrame { count[f] += 1 }
            var factor = (0..<n).map { f -> Double in
                var x = (cfg.frameWeightBrightness / max(bright[f], 1)).squareRoot()
                if cfg.frameWeight >= 2 { x = max(x, (cfg.frameWeightCount / max(count[f], 1)).squareRoot()) }
                return min(max(x, 1), cfg.frameWeightMost)
            }
            if cfg.frameWeightShuffle != 0 {
                var state = cfg.frameWeightShuffle &* 0x9E3779B97F4A7C15 | 1
                for i in stride(from: n - 1, to: 0, by: -1) {
                    state = state &* 6364136223846793005 &+ 1442695040888963407
                    factor.swapAt(i, Int((state >> 33) % UInt64(i + 1)))
                }
            }
            for o in 0..<pr.oFrame.count { pr.oInvSigma[o] /= factor[pr.oFrame[o]] }
            let sorted = factor.sorted()
            cfg.log?(String(format: "round %d: frame weights%@: sigma factor median %.2f, 90 %% of frames under %.2f, largest %.2f, %d of %d frames above 1.5",
                            round, cfg.frameWeightShuffle != 0 ? " (shuffled)" : "", sorted[n / 2], sorted[min(n - 1, n * 9 / 10)], sorted[n - 1],
                            factor.filter { $0 > 1.5 }.count, n))
        }
        depths = pr.oRange.filter { $0 > 0 }.count
        pr.shape()

        var (cost, imu) = pr.cost(s)
        let cost0 = cost, imu0 = imu
        // Levenberg-Marquardt; the damping follows how well a step met its prediction (Nielsen)
        var lambda = cfg.startLambda, iterations = 0, up = 2.0
        while iterations < cfg.iterations {
            iterations += 1
            guard let next = pr.trial(s, lambda: lambda) else {
                lambda *= up; up *= 2
                if lambda > 1e12 { break }
                continue
            }
            let (c, i) = pr.cost(next)
            let ratio = (cost - c) / max(pr.predicted, 1e-12)
            if cfg.trace { cfg.log?(String(format: "  %d: lambda %.0e, error %.0f -> %.0f (IMU %.0f), of the predicted gain %.2f", iterations, lambda, cost, c, i, ratio)) }
            if c < cost {
                let gain = (cost - c) / cost
                s = next; cost = c; imu = i
                lambda = max(lambda * max(1.0 / 3, 1 - pow(2 * ratio - 1, 3)), 1e-10); up = 2
                if gain < cfg.relativeTolerance { break }
            } else {
                lambda *= up; up *= 2
                if lambda > 1e12 { break }
            }
        }
        cfg.log?(String(format: "round %d: %d points, %d observations; error %.0f -> %.0f in %d iterations; bias accel %.3f %.3f %.3f gyro %.4f %.4f %.4f; IMU part %.0f -> %.0f (%d factors); matrix %.0f MB; %.0f s",
                        round, points, used, cost0, cost, iterations, s.ba.x, s.ba.y, s.ba.z, s.bg.x, s.bg.y, s.bg.z,
                        imu0, imu, n - 1, Double(pr.matrix.count) * 8 / 1e6, Date().timeIntervalSince(began)))
        lastProblem = pr
        if camera { cfg.log?(String(format: "round %d: readout time %+.2f ms, k1 %+.4f", round, s.cam.x, 0.01 * s.cam.y)) }
    }
    if stopped {
        return WholeFitResult(R: s.R, p: s.p, v: s.v, accelBias: s.ba, gyroBias: s.bg, points: 0, observations: 0, stopped: true)
    }
    var residuals: [(frame: Int32, track: Int32, x: Double, y: Double, rx: Double, ry: Double, z: Double)] = []
    // what the pictures still miss by, for comparing fits of one recording under different settings
    var misfitSigma = 0.0, misfitRms = 0.0, pictureError = 0.0
    if let pr = lastProblem, pr.oFrame.count > 0 {
        var squares: [Double] = []
        squares.reserveCapacity(pr.oFrame.count)
        let limit = cfg.huber
        for q in 0..<(pr.start.count - 1) {
            for o in pr.start[q]..<pr.start[q + 1] {
                let f = pr.oFrame[o], pc = s.R[f].transpose * (s.X[q] - s.p[f])
                let seen = camera ? SIMD2(pr.oX[o], pr.oY[o]) + s.cam.x * pr.oReadout[o] + s.cam.y * pr.oK1[o] : SIMD2(pr.oX[o], pr.oY[o])
                let rx = input.focal * (pc.x / pc.z - seen.x), ry = input.focal * (pc.y / pc.z - seen.y)
                let r2 = rx * rx + ry * ry
                squares.append(r2)
                let e = r2.squareRoot() * pr.oInvSigma[o]
                pictureError += e <= limit ? e * e : limit * (2 * e - limit)
            }
        }
        misfitRms = (squares.reduce(0, +) / Double(2 * squares.count)).squareRoot()
        squares.sort()
        misfitSigma = (squares[squares.count / 2] / 1.3863).squareRoot()
        pictureError /= Double(squares.count)
        cfg.log?(String(format: "misfit after the fit: sigma %.4f px (from the median), rms %.4f px, picture error per observation %.4f, %d observations, %d points",
                        misfitSigma, misfitRms, pictureError, squares.count, points))
    }
    if cfg.residualDump != nil, let pr = lastProblem {
        for q in 0..<(pr.start.count - 1) {
            for o in pr.start[q]..<pr.start[q + 1] {
                let f = pr.oFrame[o], pc = s.R[f].transpose * (s.X[q] - s.p[f])
                residuals.append((Int32(f), pointID[q], input.focal * pr.oX[o], input.focal * pr.oY[o], input.focal * (pc.x / pc.z - pr.oX[o]), input.focal * (pc.y / pc.z - pr.oY[o]), pc.z))
            }
        }
    }
    return WholeFitResult(R: s.R, p: s.p, v: s.v, accelBias: s.ba, gyroBias: s.bg, points: points, observations: used, depths: depths,
                          pointID: pointID, pointX: s.X, levelling: levelling, seconds: Date().timeIntervalSince(began),
                          readout: camera ? 0.001 * s.cam.x : nil, k1: camera ? 0.01 * s.cam.y : nil,
                          misfitSigma: misfitSigma, misfitRms: misfitRms, pictureError: pictureError, residuals: residuals)
}

// MARK: - After the recording pass

/// The whole-recording fit started from the pass's result. `whole` gets the fitted path, in a
/// world with up = +z; returned: the fitted points by track, or nil if nothing was done.
/// The fit runs on every `every`-th frame; the frames between get the change of their
/// neighbours, so the path keeps every frame.
public func refineWithWholeFit(_ whole: inout VioResult, ids: [[Int32]], rays: [[SIMD3<Float>]], focal: Double,
                        imuT: [Double], gyro: [V3], accel: [V3], every: Int = 3,
                        loops: [LoopClosure] = [], arkit: ArkitPath? = nil, clockOffset: Double = 0,
                        ranges: [[Float]]? = nil, frameInfo: [WholeFitFrameInfo]? = nil,
                        rowScale: [Double]? = nil, rowsAlongX: Bool = false,
                        config: WholeFitConfig = WholeFitConfig()) -> (ids: [Int32], X: [V3], readout: Double?, k1: Double?)? {
    let n = whole.t.count
    guard n >= 8, ids.count == n, rays.count == n, imuT.count > 10 else { return nil }
    // With ARKit asked for, the fit starts from ARKit's path instead of ours: its steps are
    // then held by ties, and what the fit changes is what our points and the IMU say against
    // it. Its row of a time on the IMU clock is its pose at that time (ArkitReference.swift).
    func arkitPose(_ tq: Double) -> (R: M3, p: V3)? {
        guard let ark = arkit, ark.t.count >= 10 else { return nil }
        let rt = ark.t
        let tc = min(max(tq, rt[0]), rt[rt.count - 1])      // the first and last frames may lie a moment outside
        if abs(tc - tq) > 0.1 { return nil }
        var lo = 0, hi = rt.count - 1                 // rt[lo] <= tc <= rt[hi]
        while hi - lo > 1 { let mid = (lo + hi) / 2; if rt[mid] <= tc { lo = mid } else { hi = mid } }
        let gap = rt[hi] - rt[lo]
        if gap <= 0 || gap > 0.2 { return nil }
        let w = (tc - rt[lo]) / gap
        return (M3(simd_slerp(ark.q[lo], ark.q[hi], w)), ark.p[lo] * (1 - w) + ark.p[hi] * w)
    }
    var fromArkit = false
    if arkit != nil {
        let poses = (0..<n).map { arkitPose(whole.t[$0] + clockOffset) }
        let covered = (0..<n).filter { poses[$0] != nil }
        if covered.count >= n / 2 {
            // Frames ARKit has no pose for (those from before the recording): our own pose,
            // carried over at the nearest frame ARKit and we both have.
            let anchors = covered.filter { whole.valid[$0] }
            var newR = whole.R, newP = whole.p, newValid = whole.valid
            var at = 0
            for k in 0..<n {
                if let a = poses[k] { newR[k] = Rot(a.R); newP[k] = a.p; newValid[k] = true; continue }
                guard whole.valid[k], !anchors.isEmpty else { newValid[k] = false; continue }
                while at + 1 < anchors.count && abs(anchors[at + 1] - k) <= abs(anchors[at] - k) { at += 1 }
                let k0 = anchors[at]
                let turn = poses[k0]!.R * M3(whole.R[k0]).transpose
                newR[k] = Rot(turn * M3(whole.R[k])); newP[k] = turn * (whole.p[k] - whole.p[k0]) + poses[k0]!.p
            }
            whole.R = newR; whole.p = newP; whole.valid = newValid
            fromArkit = true
            if covered.count < n { whole.odometry.log.append("whole fit: ARKit has no pose for \(n - covered.count) of \(n) frames; they start from \(OurVIOName.own)'s own path") }
        } else {
            whole.odometry.log.append("whole fit: ARKit has a pose for only \(covered.count) of \(n) frames, so it was left out")
        }
    }
    let located = (0..<n).filter { whole.valid[$0] }
    guard located.count >= 2 else { return nil }
    // a position for every frame: between located frames along the straight line, outside held
    var p = whole.p
    var at = 0
    for k in 0..<n where !whole.valid[k] {
        while at + 1 < located.count && located[at + 1] < k { at += 1 }
        let a = located[at], b = located[min(at + 1, located.count - 1)]
        if k <= a { p[k] = whole.p[a] } else if k >= b { p[k] = whole.p[b] } else {
            let w = (whole.t[k] - whole.t[a]) / max(whole.t[b] - whole.t[a], 1e-9)
            p[k] = whole.p[a] * (1 - w) + whole.p[b] * w
        }
    }
    let chosen = Array(stride(from: 0, to: n, by: max(every, 1)))
    var input = WholeFitInput(time: chosen.map { whole.t[$0] }, startR: chosen.map { M3(whole.R[$0]) }, startP: chosen.map { p[$0] },
                              focal: focal, obsFrame: [], obsTrack: [], obsX: [], obsY: [],
                              imuTime: imuT, gyro: gyro, accel: accel, frameSigma: nil)
    if let info = frameInfo, info.count == n { input.brightness = chosen.map { Double(info[$0].brightness) } }
    if let rows = rowScale, rows.count == n { input.rowScale = chosen.map { rows[$0] }; input.rowsAlongX = rowsAlongX }
    let withDepth = ranges.map { $0.count == n } ?? false
    if withDepth { input.obsRange = [] }
    for (j, k) in chosen.enumerated() {
        for (m, (id, ray)) in zip(ids[k], rays[k]).enumerated() where ray.z > 1e-6 {
            input.obsFrame.append(Int32(j)); input.obsTrack.append(id)
            input.obsX.append(Double(ray.x / ray.z)); input.obsY.append(Double(ray.y / ray.z))
            if withDepth { input.obsRange!.append(m < ranges![k].count ? Double(ranges![k][m]) : 0) }
        }
    }
    // A place seen again (loop closing, on the path as it was before this fit): B from A is what
    // the path said plus the drift the pictures found, in A's axes. The loop's frames are
    // moved to the nearest fitted ones; the drift hardly changes over a frame or two.
    let step = max(every, 1)
    var loopTies = 0, arkitTies = 0
    for l in loops where !fromArkit && l.a >= 0 && l.b < n && l.a < l.b {
        let ja = min((l.a + step / 2) / step, chosen.count - 1), jb = min((l.b + step / 2) / step, chosen.count - 1)
        guard ja < jb else { continue }
        let Ra = M3(whole.R[chosen[ja]])
        input.ties.append(WholeFitTie(a: ja, b: jb, position: Ra.transpose * (p[chosen[jb]] - p[chosen[ja]] + l.drift),
                                      positionSigma: config.loopSigma))
        loopTies += 1
    }
    // ARKit's motion from one fitted frame to the next (only if asked for: the result is then
    // no longer ours alone).
    if fromArkit {
        var last = arkitPose(whole.t[chosen[0]] + clockOffset)
        for j in 1..<chosen.count {
            let now = arkitPose(whole.t[chosen[j]] + clockOffset)
            if let a = last, let b = now {
                let d = a.R.transpose * (b.p - a.p)
                input.ties.append(WholeFitTie(a: j - 1, b: j, position: d,
                                              positionSigma: config.arkitStep + config.arkitRelative * simd_length(d),
                                              rotation: a.R.transpose * b.R, rotationSigma: config.arkitDeg * .pi / 180,
                                              huber: config.tieHuber))
                arkitTies += 1
            }
            last = now
        }
    }
    var cfg = config
    var lines: [String] = []
    let outer = cfg.log
    cfg.log = { lines.append("whole fit, " + $0); outer?($0) }
    let fit = wholeFit(input, config: cfg)
    guard !fit.stopped, fit.points > 0, fit.p.allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }) else { return nil }
    // every frame: its start pose in the fit's world, moved by the change of the fitted frames around it
    let Q = fit.levelling
    var shift = [V3](), turn = [Rot]()
    for (j, k) in chosen.enumerated() {
        shift.append(fit.p[j] - Q * p[k])
        turn.append(Rot(fit.R[j] * (Q * M3(whole.R[k])).transpose))
    }
    for k in 0..<n {
        let j = min(k / max(every, 1), chosen.count - 1), j2 = min(j + 1, chosen.count - 1)
        let w = j2 > j ? Double(k - chosen[j]) / Double(chosen[j2] - chosen[j]) : 0
        whole.p[k] = Q * p[k] + shift[j] * (1 - w) + shift[j2] * w
        whole.R[k] = simd_slerp(turn[j], turn[j2], min(w, 1)) * Rot(Q * M3(whole.R[k]))
        whole.valid[k] = true
    }
    whole.up = V3(0, 0, 1)
    whole.odometry.log += lines
    if let url = config.residualDump {
        var text = "# fit_frame pass_frame t_s track x_px y_px rx_px ry_px depth_m\n"
        for r in fit.residuals {
            let j = Int(r.frame)
            text += String(format: "%d %d %.6f %d %.2f %.2f %.4f %.4f %.4f\n", j, chosen[j], whole.t[chosen[j]] + clockOffset, r.track, r.x, r.y, r.rx, r.ry, r.z)
        }
        try? text.write(to: url, atomically: true, encoding: .utf8)
        // per fitted frame: the mean turn rate over the frame interval around it, brightness, sharpness
        var frames = "# fit_frame pass_frame t_s turn_rad_s brightness sharpness\n"
        var i0 = 0
        for (j, k) in chosen.enumerated() {
            let tk = whole.t[k]
            while i0 < imuT.count && imuT[i0] < tk - 1.0 / 60 { i0 += 1 }
            var sum = 0.0, count = 0, i = i0
            while i < imuT.count && imuT[i] <= tk + 1.0 / 60 { sum += simd_length(gyro[i]); count += 1; i += 1 }
            let info = frameInfo.flatMap { k < $0.count ? $0[k] : nil }
            frames += String(format: "%d %d %.6f %.5f %.2f %.3f\n", j, k, tk + clockOffset, count > 0 ? sum / Double(count) : .nan,
                             info?.brightness ?? .nan, info?.sharpness ?? .nan)
        }
        try? frames.write(to: URL(fileURLWithPath: url.path + ".frames"), atomically: true, encoding: .utf8)
    }
    if let r = fit.readout, let k = fit.k1 {
        whole.odometry.log.append(String(format: "whole fit: readout time %+.2f ms, k1 %+.4f, estimated in the fit", 1000 * r, k))
    }
    if withDepth {
        whole.odometry.log.append("whole fit: the LiDAR's distance went in for \(fit.depths) of \(fit.observations) observations")
    }
    if loopTies + arkitTies > 0 {
        whole.odometry.log.append("whole fit: \(loopTies) places seen again and \(arkitTies) steps of ARKit's motion went in as ties")
    }
    whole.odometry.log.append(String(format: "whole fit: %d frames of %d, %d points, %d observations, %.1f s; bias accel %.3f %.3f %.3f m/s^2, gyro %.4f %.4f %.4f rad/s",
                                     chosen.count, n, fit.points, fit.observations, fit.seconds,
                                     fit.accelBias.x, fit.accelBias.y, fit.accelBias.z, fit.gyroBias.x, fit.gyroBias.y, fit.gyroBias.z))
    return (fit.pointID, fit.pointX, fit.readout, fit.k1)
}

// MARK: - LiDAR depth of the tracked points

/// One depth picture (millimetres in 16 bits) or confidence picture (0 low to 2 high, 8 bits) of
/// a recording, as stored: row by row, `bits` per pixel, 16-bit values big-endian if `big`.
public struct DepthPicture {
    public var width: Int
    public var height: Int
    public var bits: Int
    public var bytes: [UInt8]
    public var big: Bool
    public init(width: Int, height: Int, bits: Int, bytes: [UInt8], big: Bool) {
        self.width = width; self.height = height; self.bits = bits; self.bytes = bytes; self.big = big
    }
}

/// Where the depth pictures of a recording come from: the app reads its files (depth/000123.png
/// or .d16z, confidence/000123.png; Odometry/DepthFiles.swift in the app).
public protocol DepthSource {
    /// Picture `number` of `folder` ("depth" or "confidence"), nil if there is none.
    func picture(_ folder: String, _ number: Int) -> DepthPicture?
}

/// The depth pictures of a recording (`DepthSource`), read at the tracked points. Only used when
/// the person asks for a fit with the LiDAR's help; such a result is no longer from the camera
/// and the motion sensors alone.
public struct LidarDepth {
    public let source: DepthSource
    public var minConfidence: UInt8 = 2
    public var maxSpread = 0.05        // the four depth pixels around a point may differ by this share
    public var nearest = 0.3, farthest = 5.0   // m

    public init(source: DepthSource) { self.source = source }

    private func picture(_ folder: String, _ number: Int) -> DepthPicture? { source.picture(folder, number) }

    /// The distance from the camera to each point [m], 0 where the LiDAR is not to be trusted.
    /// `at`: the points as shares of the image's width and height (0 to 1, pixel centres);
    /// `rays`: the same points as unit rays in the camera frame, to turn depth into distance.
    public func ranges(frame number: Int, at: [SIMD2<Float>], rays: [SIMD3<Float>]) -> [Float] {
        var out = [Float](repeating: 0, count: at.count)
        guard let d = picture("depth", number), d.bits == 16, let c = picture("confidence", number), c.bits == 8,
              c.width == d.width, c.height == d.height else { return out }
        func depth(_ x: Int, _ y: Int) -> Double {
            let i = (y * d.width + x) * 2
            let v = d.big ? (UInt16(d.bytes[i]) << 8 | UInt16(d.bytes[i + 1])) : (UInt16(d.bytes[i + 1]) << 8 | UInt16(d.bytes[i]))
            return Double(v) / 1000
        }
        for (k, point) in at.enumerated() where k < rays.count && rays[k].z > 1e-6 {
            let u = Double(point.x) * Double(d.width) - 0.5, v = Double(point.y) * Double(d.height) - 0.5
            let x0 = Int(u.rounded(.down)), y0 = Int(v.rounded(.down))
            guard x0 >= 0, y0 >= 0, x0 < d.width - 1, y0 < d.height - 1 else { continue }
            let a = u - Double(x0), b = v - Double(y0)
            let q = [depth(x0, y0), depth(x0 + 1, y0), depth(x0, y0 + 1), depth(x0 + 1, y0 + 1)]
            let least = min(c.bytes[y0 * c.width + x0], c.bytes[y0 * c.width + x0 + 1],
                            c.bytes[(y0 + 1) * c.width + x0], c.bytes[(y0 + 1) * c.width + x0 + 1])
            guard least >= minConfidence, q.min()! > nearest, q.max()! < farthest, q.max()! - q.min()! < maxSpread * q.min()! else { continue }
            let z = (1 - a) * (1 - b) * q[0] + a * (1 - b) * q[1] + (1 - a) * b * q[2] + a * b * q[3]
            out[k] = Float(z) / rays[k].z      // depth is along the camera's axis; the ray is of unit length
        }
        return out
    }
}
