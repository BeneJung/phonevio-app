//
//  MountingCalibration.swift
//  Our VIO
//
//  How the camera sits in the phone (the camera-to-IMU rotation), from the recording itself,
//  beside the camera delay of CameraDelay.swift (the method's
//  design notes, section 3). Until now it came from the known geometry of the iPhone (`iPhoneMounting`); the
//  time offset and the lever arm already came from the data, and this is the same for the
//  rotation, for a device whose geometry is not known.
//
//  Two steps, both from the gyro against what the pictures say:
//  1. Coarse: the camera's turn rate between frames 66 ms apart (`turnBetween`) against the
//     gyro's, one rotation for all (Kabsch), snapped to the nearest of the 24 axis-aligned
//     mountings. Translation leaks into that rotation-only model, so it is good to several
//     degrees only (prototype: up to 6 deg off), but far better than the 45 deg that tell one
//     axis-aligned mounting from the next: another device, or the front camera.
//  2. Fine (hand-eye): the odometry is run with the gyro barely trusted, so that its rotations
//     come from the pictures; the gyro's rotation over 0.5 s against the odometry's over the
//     same 0.5 s, one rotation and a gyro bias for all. EuRoC's known mounting to 0.26 and
//     0.42 deg, an injected 3 deg to 0.13 deg (prototype, design notes section 3.1). The delay is
//     then estimated again with the new rotation; after a quarter or half turn found by the
//     coarse step, the fine step runs once more with it (`MountingConfig.rounds`).
//  It needs turns about at least two axes: about one axis alone the rotation about it cannot be
//  seen, and hand-held phone recordings mostly turn about one. The gates say so (`trusted`).
//
//  Used only when asked for (`RecordingPassConfig.mountingCalibration`, off by default):
//  measured and logged, or measured and applied when trusted.
//

import Foundation
import simd

/// How the camera sits in an iPhone (the back camera, its picture as stored): the camera's axes
/// (x right, y down, z forward in the picture) in the device's axes, as columns. The nominal
/// mounting every estimate is compared with (`R_IMU_CAM_REAR` of phonevio's camera.py).
public let iPhoneMounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))

/// The switch: off (the mounting as given), measure (logged only), apply (used when trusted).
public enum MountingCalibration: Int {
    case off = 0, measure = 1, apply = 2
}

/// The settings of the estimate and its gates (design notes section 3.2, with the values measured there).
public struct MountingConfig {
    public var span = 0.5                 // s between the two frames of a pair (fine step)
    public var gyroSigma = 1.0            // rad/s, the odometry's gyro prior in the fine step (barely trusted)
    // Fine step and delay, alternated: once, or twice when the coarse step turned the mounting by
    // a quarter or half turn (the delay found with the given axes is then not to be trusted).
    // Measured on EuRoC (truth 0): one round 0.26 and 0.42 deg, two 0.32 and 0.50, three 0.31 and
    // 0.44; the second odometry run moves the estimate by its own noise, not towards the truth.
    public var rounds = 1
    public var biasRounds = 3             // gyro bias updated from the mean residual
    public var coarseSpan = 0.066         // s between the two frames of a pair (coarse step)
    public var minPairs = 60              // 30 s of located motion at 0.5 s (EuRoC 289 and 365, phones 31-231)
    public var minExcitation = 0.06       // rad/s, about the second axis (EuRoC 0.067-0.085, 77140aa721 0.040)
    public var maxHalvesDeg = 1.0         // the two halves' estimates apart (EuRoC 0.15 and 0.54, phones 1.04-3.62)
    public var maxResidual = 0.01         // rad per pair, median (EuRoC 0.002, phones 0.005-0.017)
    public var maxAngleDeg = 10.0         // fine step from the coarse mounting
    public var maxCoarseDeg = 15.0        // coarse step from the axis-aligned mounting it snaps to
    public init() {}
}

/// What the estimate found. `mounting` has the camera's axes in the device's axes as columns,
/// as `RecordingPassConfig.mounting`.
public struct MountingEstimate {
    public var mounting: M3
    public var start: M3                  // the mounting the pass was given
    public var coarse: M3                 // the axis-aligned mounting the coarse step chose (`start` unless the data says otherwise)
    public var coarseAngleDeg: Double?    // the coarse step's rotation from its snap; nil: no coarse estimate
    public var angleToNominalDeg: Double  // from `iPhoneMounting`
    public var rotationVectorDeg: V3      // from `iPhoneMounting`, in its camera axes
    public var angleToStartDeg: Double
    public var pairs: Int
    public var excitation: V3             // rad/s, square roots of the eigenvalues of the visual turn rates' covariance, largest first
    public var residual: Double           // rad, median over the pairs
    public var halvesApartDeg: Double
    public var gyroBias: V3               // rad/s, in the camera axes of the mounting before the last fine step (not quite `mounting`'s)
    public var delay: Double              // s, the delay of the last round
    public var delayEstimate: CameraDelayEstimate?
    public var trusted: Bool
    public var reason: String?            // the first gate that failed

    /// The lines of the pass log: the estimate, and, if the coarse step found another
    /// axis-aligned mounting, that one.
    public func logLines(applied: Bool) -> [String] {
        let v = rotationVectorDeg, e = excitation
        let given = !isSame(start, iPhoneMounting)   // a mounting other than the iPhone's was given (a dataset's)
        var line = String(format: "camera-IMU rotation %.2f deg from the iPhone's (rotation vector %.2f %.2f %.2f deg; %@; halves %.2f deg apart, excitation %.3f %.3f %.3f rad/s, residual %.4f rad, %d pairs, gyro bias %.4f %.4f %.4f rad/s, delay %.2f ms)",
                          angleToNominalDeg, v.x, v.y, v.z, trusted ? "trusted" : "not trusted: " + (reason ?? ""), halvesApartDeg,
                          e.x, e.y, e.z, residual, pairs, gyroBias.x, gyroBias.y, gyroBias.z, 1000 * delay)
        if given { line += String(format: "; %.2f deg from the mounting given", angleToStartDeg) }
        line += applied ? "; applied" : given ? "; kept the mounting given" : "; kept the iPhone's"
        var lines = [line]
        if !isSame(coarse, start) {
            lines.append("camera-IMU rotation: the coarse step found another axis-aligned mounting, " + mountingText(coarse)
                         + String(format: ", %.1f deg from the one given (the tracks were followed with the given one's gyro axes)",
                                  angleBetween(start, coarse)))
        }
        return lines
    }

    /// For summary.json and mounting.json: the fields of the estimate, the matrices also as rows
    /// (`R_imu_cam`, as phonevio writes it).
    public var json: [String: Any] {
        var d: [String: Any] = [
            "R_imu_cam": rows(mounting), "start_R_imu_cam": rows(start), "coarse_R_imu_cam": rows(coarse),
            "angle_to_nominal_deg": angleToNominalDeg, "rotation_vector_deg": [rotationVectorDeg.x, rotationVectorDeg.y, rotationVectorDeg.z],
            "angle_to_start_deg": angleToStartDeg, "pairs": pairs, "excitation_rad_s": [excitation.x, excitation.y, excitation.z],
            "residual_rad": residual, "halves_apart_deg": halvesApartDeg, "gyro_bias_rad_s": [gyroBias.x, gyroBias.y, gyroBias.z],
            "delay_s": delay, "trusted": trusted,
        ]
        if let a = coarseAngleDeg { d["coarse_angle_deg"] = a }
        if let r = reason { d["reason"] = r }
        if let e = delayEstimate { d["delay_trusted"] = e.trusted }
        return d
    }

    /// The estimate as `json` wrote it (mounting.json), without the delay's own estimate; nil if
    /// a field is missing.
    public init?(json d: [String: Any]) {
        func matrix(_ key: String) -> M3? {
            guard let r = d[key] as? [[NSNumber]], r.count == 3, r.allSatisfy({ $0.count == 3 }) else { return nil }
            return M3(rows: r.map { V3($0[0].doubleValue, $0[1].doubleValue, $0[2].doubleValue) })
        }
        func vector(_ key: String) -> V3? {
            guard let v = d[key] as? [NSNumber], v.count == 3 else { return nil }
            return V3(v[0].doubleValue, v[1].doubleValue, v[2].doubleValue)
        }
        func number(_ key: String) -> Double? { (d[key] as? NSNumber)?.doubleValue }
        guard let m = matrix("R_imu_cam"), let start = matrix("start_R_imu_cam"), let coarse = matrix("coarse_R_imu_cam"),
              let pairs = number("pairs"), let excitation = vector("excitation_rad_s"), let residual = number("residual_rad"),
              let halves = number("halves_apart_deg"), let bias = vector("gyro_bias_rad_s"), let delay = number("delay_s"),
              let trusted = (d["trusted"] as? NSNumber)?.boolValue else { return nil }
        self.init(mounting: m, start: start, coarse: coarse, coarseAngleDeg: number("coarse_angle_deg"), pairs: Int(pairs),
                  excitation: excitation, residual: residual, halvesApartDeg: halves, gyroBias: bias, delay: delay,
                  delayEstimate: nil, trusted: trusted, reason: d["reason"] as? String)
    }

    public init(mounting: M3, start: M3, coarse: M3, coarseAngleDeg: Double?, pairs: Int, excitation: V3, residual: Double,
                halvesApartDeg: Double, gyroBias: V3, delay: Double, delayEstimate: CameraDelayEstimate?, trusted: Bool, reason: String?) {
        self.mounting = mounting; self.start = start; self.coarse = coarse; self.coarseAngleDeg = coarseAngleDeg
        let fromNominal = rotationVector(simd_quatd(iPhoneMounting.transpose * mounting))
        angleToNominalDeg = simd_length(fromNominal) * 180 / .pi
        rotationVectorDeg = fromNominal * 180 / .pi
        angleToStartDeg = angleBetween(start, mounting)
        self.pairs = pairs; self.excitation = excitation; self.residual = residual; self.halvesApartDeg = halvesApartDeg
        self.gyroBias = gyroBias; self.delay = delay; self.delayEstimate = delayEstimate; self.trusted = trusted; self.reason = reason
    }
}

/// The matrix as rows, for JSON.
private func rows(_ m: M3) -> [[Double]] { (0..<3).map { r in (0..<3).map { c in m[c][r] } } }

/// "M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))": columns, as written in the code.
public func mountingText(_ m: M3) -> String {
    func v(_ c: V3) -> String { String(format: "V3(%g, %g, %g)", c.x + 0, c.y + 0, c.z + 0) }
    return "M3(" + v(m[0]) + ", " + v(m[1]) + ", " + v(m[2]) + ")"
}

private func isSame(_ a: M3, _ b: M3) -> Bool {
    simd_length(a[0] - b[0]) + simd_length(a[1] - b[1]) + simd_length(a[2] - b[2]) < 1e-9
}

/// The angle between two rotations [deg].
public func angleBetween(_ a: M3, _ b: M3) -> Double {
    simd_length(rotationVector(simd_quatd(a.transpose * b))) * 180 / .pi
}

/// The rotation X that turns the vectors b_i onto a_i best (maximises sum w_i a_i . X b_i),
/// from H = sum w_i b_i a_i^T: X = V U^T for H = U S V^T, with the third axes taken as the cross
/// product of the first two, which keeps X a rotation (Kabsch). The singular vectors come from
/// the eigenvectors of H^T H. nil if the vectors do not span two directions.
public func kabschRotation(_ H: M3) -> M3? {
    let e = symmetricEigen(H.transpose * H)
    let v1 = e.vectors[2], v2 = e.vectors[1]
    let h1 = H * v1, h2 = H * v2
    let n1 = simd_length(h1)
    guard n1 > 1e-300 else { return nil }
    let u1 = h1 / n1
    let o2 = h2 - simd_dot(u1, h2) * u1
    let n2 = simd_length(o2)
    guard n2 > 1e-12 * n1 else { return nil }
    let u2 = o2 / n2
    let V = M3(columns: (v1, v2, simd_cross(v1, v2)))
    let U = M3(columns: (u1, u2, simd_cross(u1, u2)))
    return V * U.transpose
}

/// The 24 rotations that take axes onto axes.
public let axisAlignedRotations: [M3] = {
    var out: [M3] = []
    for perm in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
        for signs in 0..<8 {
            var rowsOf = [V3](repeating: V3(0, 0, 0), count: 3)
            for r in 0..<3 { rowsOf[r][perm[r]] = (signs >> (2 - r)) & 1 == 0 ? 1 : -1 }
            let m = M3(rows: rowsOf)
            if m.determinant > 0 { out.append(m) }
        }
    }
    return out
}()

/// The axis-aligned rotation nearest to R, and the angle between the two [deg]
/// (`nearest_axis_aligned` of phonevio's camera.py).
public func nearestAxisAligned(_ R: M3) -> (rotation: M3, angleDeg: Double) {
    var best = axisAlignedRotations[0], bestAngle = Double.infinity
    for C in axisAlignedRotations {
        let a = angleBetween(C, R)
        if a < bestAngle { best = C; bestAngle = a }
    }
    return (best, bestAngle)
}

/// Robust weights from residual lengths: 1 up to 2 x 1.4826 x their median, falling off beyond.
private func huberWeights(_ r: [Double], floor: Double) -> [Double] {
    let limit = 2 * 1.4826 * median(r) + floor
    return r.map { $0 <= limit ? 1 : limit / $0 }
}

// MARK: - Coarse step

/// The coarse step: the rotation X with gyro ~ X camera + bias between the camera's turn rates
/// over pairs `span` s apart (`turnBetween`, as `estimateCameraDelay`) and the gyro's mean rate
/// over the same pairs at `delay`; nil with fewer than 30 pairs. `gyro` in the camera axes the
/// rotation is to be measured against.
public func coarseMountingRotation(t: [Double], ids: [[Int32]], rays: [[SIMD3<Float>]], imuT: [Double], gyro: [V3],
                                   delay: Double, span: Double = 0.066) -> (rotation: M3, pairs: Int)? {
    let n = t.count
    guard n >= 10, imuT.count >= 10 else { return nil }
    var dts: [Double] = []
    for k in 1..<n { dts.append(t[k] - t[k - 1]) }
    let stride = max(1, Int((span / median(dts)).rounded()))
    var ta: [Double] = [], tb: [Double] = [], wc: [V3] = []
    var k = 0
    while k + stride < n {
        let j = k + stride
        defer { k += stride }
        if t[j] - t[k] > 3 * span { continue }
        var at: [Int32: Int] = [:]
        for (i, id) in ids[k].enumerated() { at[id] = i }
        var a: [V3] = [], b: [V3] = []
        for (i, id) in ids[j].enumerated() {
            if let m = at[id] { a.append(V3(rays[k][m])); b.append(V3(rays[j][i])) }
        }
        guard let w = turnBetween(a, b) else { continue }
        ta.append(t[k]); tb.append(t[j]); wc.append(w / (t[j] - t[k]))
    }
    let P = wc.count
    if P < 30 { return nil }
    // The gyro's turn up to any time, so its mean rate over a pair is two lookups.
    var gt: [Double] = [], G: [V3] = []
    var before = V3(0, 0, 0)
    for i in 0..<imuT.count where gt.isEmpty || imuT[i] > gt[gt.count - 1] {
        if let last = gt.last {
            G.append(G[G.count - 1] + 0.5 * (gyro[i] + before) * (imuT[i] - last))
        } else {
            G.append(V3(0, 0, 0))
        }
        gt.append(imuT[i])
        before = gyro[i]
    }
    let wg = (0..<P).map { (interpolate(tb[$0] + delay, gt, G, mixV) - interpolate(ta[$0] + delay, gt, G, mixV)) / (tb[$0] - ta[$0]) }
    // Weighted Kabsch with a free bias, Huber-weighted, 4 rounds.
    var weight = [Double](repeating: 1, count: P)
    var X = matrix_identity_double3x3
    for _ in 0..<4 {
        let sum = weight.reduce(0, +)
        var ms = V3(0, 0, 0), md = V3(0, 0, 0)
        for i in 0..<P { ms += weight[i] * wc[i]; md += weight[i] * wg[i] }
        ms /= sum; md /= sum
        var H = M3(0)
        for i in 0..<P { H += (weight[i] / sum) * outer(wc[i] - ms, wg[i] - md) }
        guard let R = kabschRotation(H) else { return nil }
        X = R
        let b = md - X * ms
        weight = huberWeights((0..<P).map { simd_length(wg[$0] - X * wc[$0] - b) }, floor: 1e-9)
    }
    return (X, P)
}

// MARK: - Fine step (hand-eye)

/// What the hand-eye fit found: `rotation` X with gyro rotation ~ X camera rotation, in the
/// camera axes of the gyro given.
public struct HandEyeFit {
    public var rotation: M3
    public var pairs: Int
    public var excitation: V3
    public var residual: Double
    public var halvesApartDeg: Double
    public var bias: V3
}

/// The fine step on poses given (`R`: world <- camera, times `t` on the clock of `imuT`): pairs
/// of located frames `span` s apart in the same map segment, the gyro's rotation over each pair
/// (bias taken out) against the poses', one rotation for all by weighted Kabsch (5 rounds,
/// Huber-like weights), the bias from the mean residual (`biasRounds`). nil with fewer than 3
/// pairs or motion about one axis only.
public func handEyeRotation(t: [Double], R: [Rot], located: [Bool], segment: [Int], imuT: [Double], gyro: [V3],
                            span: Double = 0.5, biasRounds: Int = 3) -> HandEyeFit? {
    let n = t.count
    guard n >= 3, imuT.count >= 2 else { return nil }
    var dts: [Double] = []
    for k in 1..<n { dts.append(t[k] - t[k - 1]) }
    let s = max(1, Int((span / median(dts)).rounded()))
    var pairs: [(Int, Int)] = []
    for k in stride(from: 0, to: n - s, by: s) {
        let j = k + s
        if located[k] && located[j] && segment[k] >= 0 && segment[k] == segment[j] && t[j] - t[k] < 2 * span { pairs.append((k, j)) }
    }
    let P = pairs.count
    guard P >= 3 else { return nil }
    let B = pairs.map { rotationVector(R[$0.0].inverse * R[$0.1]) }   // the pictures' turn, camera axes
    let dt = pairs.map { t[$0.1] - t[$0.0] }
    /// Weighted Kabsch of A against B, 5 rounds with Huber-like weights.
    func fit(_ A: [V3], _ sel: [Int]) -> (X: M3, weight: [Double], r: [Double])? {
        var w = [Double](repeating: 1, count: sel.count)
        var X = matrix_identity_double3x3, r: [Double] = []
        for _ in 0..<5 {
            var H = M3(0)
            for (i, p) in sel.enumerated() { H += w[i] * outer(B[p], A[p]) }
            guard let Y = kabschRotation(H) else { return nil }
            X = Y
            r = sel.map { simd_length(A[$0] - X * B[$0]) }
            w = huberWeights(r, floor: 1e-12)
        }
        return (X, w, r)
    }
    var bias = V3(0, 0, 0)
    var A: [V3] = []
    var last: (X: M3, weight: [Double], r: [Double])?
    for _ in 0..<max(1, biasRounds) {
        let g = GyroRotation(t: imuT, rate: gyro.map { $0 - bias })
        A = pairs.map { rotationVector(g.at(t[$0.0]).inverse * g.at(t[$0.1])) }   // the gyro's turn, its axes
        guard let f = fit(A, Array(0..<P)) else { return nil }
        last = f
        var sum = V3(0, 0, 0), wdt = 0.0
        for i in 0..<P { sum += f.weight[i] * (A[i] - f.X * B[i]); wdt += f.weight[i] * dt[i] }
        bias += sum / max(wdt, 1e-12)
    }
    guard let f = last, let first = fit(A, Array(0..<(P / 2))), let second = fit(A, Array((P / 2)..<P)) else { return nil }
    // How much the pictures turned about each axis: rates' covariance, its eigenvalues.
    let rates = (0..<P).map { B[$0] / dt[$0] }
    var mean = V3(0, 0, 0)
    for v in rates { mean += v }
    mean /= Double(P)
    var C = M3(0)
    for v in rates { C += outer(v - mean, v - mean) }
    C = C * (1 / Double(max(P - 1, 1)))
    let ev = symmetricEigen(C).values
    let excitation = V3(max(ev.z, 0).squareRoot(), max(ev.y, 0).squareRoot(), max(ev.x, 0).squareRoot())
    return HandEyeFit(rotation: f.X, pairs: P, excitation: excitation, residual: median(f.r),
                      halvesApartDeg: angleBetween(first.X, second.X), bias: bias)
}

// MARK: - The estimate

/// The mounting from a recording's tracks and gyro. `t`, `ids`, `rays`: the tracked frames
/// (frame clock); `imuT`, `deviceGyro`: the gyro in the device's axes; `start`: the mounting
/// given; `delay`: the camera delay with it (t_imu = t_frame + delay). `focal`, `dim`, `odometry`:
/// what the pass's odometry is run with; its gyro prior is replaced by `config.gyroSigma`.
/// `assumedDelay`, `estimateDelay`, `delaySearch`: how the pass finds its delay, which is found
/// again with each new mounting. nil if there is too little for the fine step.
public func estimateMounting(t: [Double], ids: [[Int32]], rays: [[SIMD3<Float>]], imuT: [Double], deviceGyro: [V3],
                             start: M3, delay: Double, focal: Double, dim: [Bool], odometry: OdometryConfig,
                             assumedDelay: Double, estimateDelay: Bool, delaySearch: Double,
                             config: MountingConfig = MountingConfig()) -> MountingEstimate? {
    guard t.count >= 10 else { return nil }
    // 1. Coarse: which axis-aligned mounting.
    var base = start
    var coarseAngle: Double?
    if let c = coarseMountingRotation(t: t, ids: ids, rays: rays, imuT: imuT, gyro: deviceGyro.map { start.transpose * $0 },
                                      delay: delay, span: config.coarseSpan) {
        let snap = nearestAxisAligned(c.rotation)
        coarseAngle = snap.angleDeg
        if snap.angleDeg <= config.maxCoarseDeg { base = start * snap.rotation }
    }
    // 2. Fine, alternated with the delay.
    var mounting = base, d = delay
    var odometryConfig = odometry
    odometryConfig.biasSigma = config.gyroSigma
    var fit: HandEyeFit?
    var delayEstimate: CameraDelayEstimate?
    for _ in 0..<(isSame(base, start) ? max(1, config.rounds) : max(2, config.rounds)) {
        let gyro = deviceGyro.map { mounting.transpose * $0 }
        let t0 = t[0] + d
        let imuRel = imuT.map { $0 - t0 }
        let run = Odometry(config: odometryConfig, focal: focal)
        run.dim = dim
        for i in 0..<imuT.count { run.addGyro(t: imuRel[i], rate: gyro[i]) }
        for k in 0..<t.count { run.add(t: t[k] + d - t0, ids: ids[k].map { Int($0) }, rays: rays[k].map { V3($0) }) }
        let res = run.result()
        guard let f = handEyeRotation(t: res.t, R: res.R, located: res.posed, segment: res.segment, imuT: imuRel, gyro: gyro,
                                      span: config.span, biasRounds: config.biasRounds) else { return nil }
        fit = f
        mounting = mounting * f.rotation
        if estimateDelay {
            delayEstimate = estimateCameraDelay(t: t, ids: ids, rays: rays, imuT: imuT, gyro: deviceGyro.map { mounting.transpose * $0 },
                                                start: assumedDelay, search: delaySearch)
            d = delayEstimate.map { $0.trusted ? $0.delay : assumedDelay } ?? assumedDelay
        }
    }
    guard let f = fit else { return nil }
    // 3. Gates.
    let fine = angleBetween(base, mounting)
    var reason: String?
    if let a = coarseAngle, a > config.maxCoarseDeg {
        reason = String(format: "the coarse step is %.1f deg from every axis-aligned mounting", a)
    } else if coarseAngle == nil {
        reason = "no coarse estimate (fewer than 30 pairs of frames)"
    } else if f.pairs < config.minPairs {
        reason = String(format: "%d pairs, fewer than %d", f.pairs, config.minPairs)
    } else if f.excitation.y < config.minExcitation {
        reason = String(format: "turned about one axis (%.3f rad/s about the second)", f.excitation.y)
    } else if f.halvesApartDeg > config.maxHalvesDeg {
        reason = String(format: "the two halves %.2f deg apart", f.halvesApartDeg)
    } else if f.residual > config.maxResidual {
        reason = String(format: "residual %.4f rad", f.residual)
    } else if fine > config.maxAngleDeg {
        reason = String(format: "%.1f deg from the axis-aligned mounting", fine)
    }
    return MountingEstimate(mounting: mounting, start: start, coarse: base, coarseAngleDeg: coarseAngle, pairs: f.pairs,
                            excitation: f.excitation, residual: f.residual, halvesApartDeg: f.halvesApartDeg, gyroBias: f.bias,
                            delay: d, delayEstimate: delayEstimate, trusted: reason == nil, reason: reason)
}

/// The estimate on a lane as the pass takes it (its delay first, as `finishRecordingPass` finds
/// it), without the rest of the pass: for ORB-SLAM3, which takes the mounting as a setting.
public func measureMounting(lane: TrackingLane, config cfg: RecordingPassConfig) -> MountingEstimate? {
    let gyro = lane.kept.map { cfg.mounting.transpose * $0.w }
    var delay = cfg.assumedDelay
    if cfg.estimateDelay, let e = estimateCameraDelay(t: lane.t, ids: lane.ids, rays: lane.rays, imuT: lane.imuT, gyro: gyro,
                                                      start: cfg.assumedDelay, search: cfg.delaySearch), e.trusted {
        delay = e.delay
    }
    return estimateMounting(t: lane.t, ids: lane.ids, rays: lane.rays, imuT: lane.imuT, deviceGyro: lane.kept.map { $0.w },
                            start: cfg.mounting, delay: delay, focal: lane.focal,
                            dim: lane.brightness.map { $0 < cfg.odometry.rotationOnlyDimBelow }, odometry: cfg.odometry,
                            assumedDelay: cfg.assumedDelay, estimateDelay: cfg.estimateDelay, delaySearch: cfg.delaySearch,
                            config: cfg.mountingCheck)
}
