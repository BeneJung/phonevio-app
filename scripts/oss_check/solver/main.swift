//
//  main.swift (scripts/oss_check/solver)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification of the unit "solver"
//  (G2oCore.swift, G2oOptimizer.swift: graph, SparseOptimizer, Levenberg / Gauss-Newton,
//  BlockSolver with the Schur complement, LinearSolverDense / LinearSolverEigen, Huber).
//
//  Reads <dir>/problems.txt written by the C++ oracle (oracle.cpp, which runs ORB-SLAM3's C++ build of
//  g2o), builds every problem with the Swift g2o replacement and the same custom vertex / edge
//  types (written here with plain, unfused Swift arithmetic, like the oracle's types compiled with
//  "#pragma clang fp contract(off)"), runs it exactly as the oracle does (traced run: init + solve(i)
//  per iteration; plain run: optimize; second phases with removeEdge / removeVertex; the
//  PoseOptimization-like rounds), writes <dir>/swift_results.txt in the oracle's format and compares
//  it with <dir>/oracle_results.txt:
//    - structure must be identical: result codes per iteration (OK / Terminate / Fail),
//      levenbergIteration, the number of iterations, optimize()'s return values, active vertex /
//      edge counts, removeEdge / removeVertex results, outlier flags of the PoseOptimization rounds;
//    - numbers are compared relative (|a-b| / max(|a|, |b|, floor), vectors normwise): chi2 and
//      lambda per iteration, the solver's b and x of the first iteration, final estimates, per-edge
//      chi2 (absolute below 1), activeChi2 / activeRobustChi2. Later b / x are shown for
//      information only (b cancels towards 0 at convergence, see compare()). Counts of
//      bit-identical numbers are given.
//      Tolerance: 1e-9 for LinearSolverDense problems, 1e-6 for LinearSolverEigen problems
//      (set when the port used an unpivoted LDLT / Accelerate; since the layer-2 integration the
//      port's LinearSolverEigen is Eigen's SimplicialLDLT bit for bit, and unary / binary edges are
//      assembled in Eigen's order). Observed: <= 6.4e-13 everywhere (the test problems' multi edges
//      and the Schur complement products are not assembled in Eigen's order).
//    - the test edges have analytic Jacobians (plain arithmetic, as in the oracle). Problems
//      named num_* use g2o's numeric Jacobian (central differences, delta 1e-9); there only the
//      first iteration is checked, because a 1-ulp difference of an error becomes a ~1e-7
//      relative Jacobian difference and the runs then separate (shown for information).
//    - micro checks, bit-exact (<dir>/micro.txt): g2o.eigenChi2 against BaseUnaryEdge::chi2 for
//      D = 1, 2, 3, 4, 6, 7, 9, 15; g2o.eigenInverse3x3Fixed / eigenInverseDynamic against
//      Matrix3d::inverse / MatrixXd::inverse (1000 random 3x3 blocks).
//  Usage: solver_check <dir>      (exit code 0 if every problem passes)
//  Build and run everything: build.sh in this folder.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//

import Foundation

// OSS_OPTIONS: OrbSlamOptions for the port by name (threads, registerTimes), comma-separated as in
// scripts/oss_run (default: every option off).
let ossEnvOptions: OrbSlamOptions = {
    var o = OrbSlamOptions()
    let unknown = o.apply(ProcessInfo.processInfo.environment["OSS_OPTIONS"] ?? "")
    if !unknown.isEmpty {
        FileHandle.standardError.write("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))\n".data(using: .utf8)!)
        exit(2)
    }
    return o
}()
OrbSlamOptions.current = ossEnvOptions

// MARK: - test vertex types (as in oracle.cpp)

/// vtype 0: 6-dof pose, additive oplus
final class TVP: g2o.BaseVertex<[Double]> {
    init() { super.init(dimension: 6, estimate: [Double](repeating: 0, count: 6)) }
    override func oplusImpl(_ u: UnsafeMutablePointer<Double>) {
        for i in 0..<6 { _estimate[i] = _estimate[i] + u[i] }
    }
}
/// vtype 2: curve parameters, additive
final class TVCurve: g2o.BaseVertex<[Double]> {
    init() { super.init(dimension: 3, estimate: [0, 0, 0]) }
    override func oplusImpl(_ u: UnsafeMutablePointer<Double>) {
        for i in 0..<3 { _estimate[i] = _estimate[i] + u[i] }
    }
}
/// vtype 5: curve parameters, oplus writes update[2] = 0 into the solver's vector first
/// (like VertexSim3Expmap with _fix_scale)
final class TVCurveFix: g2o.BaseVertex<[Double]> {
    init() { super.init(dimension: 3, estimate: [0, 0, 0]) }
    override func oplusImpl(_ u: UnsafeMutablePointer<Double>) {
        u[2] = 0
        for i in 0..<3 { _estimate[i] = _estimate[i] + u[i] }
    }
}
/// vtype 3: 2D point, additive
final class TVPoint2: g2o.BaseVertex<[Double]> {
    init() { super.init(dimension: 2, estimate: [0, 0]) }
    override func oplusImpl(_ u: UnsafeMutablePointer<Double>) {
        for i in 0..<2 { _estimate[i] = _estimate[i] + u[i] }
    }
}
/// vtype 4: g2o::VertexSE3Expmap (setEstimate(SE3Quat::exp(update) * estimate()))
final class TVSE3: g2o.BaseVertex<g2o.SE3Quat> {
    init() { super.init(dimension: 6, estimate: g2o.SE3Quat()) }
    override func oplusImpl(_ u: UnsafeMutablePointer<Double>) {
        let upd = [u[0], u[1], u[2], u[3], u[4], u[5]]
        setEstimate(g2o.SE3Quat.exp(upd) * estimate())
    }
}

// MARK: - test edge types (as in oracle.cpp)

@inline(__always) func project(_ a: [Double], _ p: Vector3d) -> (Double, Double) {
    let X0 = p.x - a[0], X1 = p.y - a[1], X2 = p.z - a[2]
    let c0 = a[4] * X2 - a[5] * X1
    let c1 = a[5] * X0 - a[3] * X2
    let c2 = a[3] * X1 - a[4] * X0
    let Y0 = X0 + c0, Y1 = X1 + c1, Y2 = X2 + c2
    return (500.0 * Y0 / Y2, 500.0 * Y1 / Y2)
}
let FX = 458.654, FY = 457.296, CX = 367.215, CY = 248.375

class TEdge: g2o.Edge {
    var meas: [Double] = []
    /// false: the numeric Jacobian of g2o.Edge (the base templates' linearizeOplus)
    var analytic = true
    /// writes J (row-major D x dim) into _jacobianOplus[k]
    @inline(__always) func setJ(_ k: Int, _ J: [Double], _ dim: Int) {
        let D = _dimension
        for r in 0..<D { for c in 0..<dim { _jacobianOplus[k].data[c * D + r] = J[r * dim + c] } }
    }
}

// MARK: - analytic Jacobians (as oracle.cpp, plain arithmetic)

/// Jp = d proj / d point (2x3), Ja = d proj / d pose (2x6), row-major
func projectJac(_ a: [Double], _ p: Vector3d) -> ([Double], [Double]) {
    let X0 = p.x - a[0], X1 = p.y - a[1], X2 = p.z - a[2]
    let c0 = a[4] * X2 - a[5] * X1
    let c1 = a[5] * X0 - a[3] * X2
    let c2 = a[3] * X1 - a[4] * X0
    let Y0 = X0 + c0, Y1 = X1 + c1, Y2 = X2 + c2
    let g: [[Double]] = [[500.0 / Y2, 0.0, -500.0 * Y0 / (Y2 * Y2)], [0.0, 500.0 / Y2, -500.0 * Y1 / (Y2 * Y2)]]
    let M: [[Double]] = [[1.0, -a[5], a[4]], [a[5], 1.0, -a[3]], [-a[4], a[3], 1.0]]
    let Sx: [[Double]] = [[0.0, X2, -X1], [-X2, 0.0, X0], [X1, -X0, 0.0]]
    var Jp = [Double](repeating: 0, count: 6), Ja = [Double](repeating: 0, count: 12)
    for r in 0..<2 {
        for c in 0..<3 {
            Jp[r * 3 + c] = (g[r][0] * M[0][c] + g[r][1] * M[1][c]) + g[r][2] * M[2][c]
            Ja[r * 6 + c] = -Jp[r * 3 + c]
            Ja[r * 6 + 3 + c] = (g[r][0] * Sx[0][c] + g[r][1] * Sx[1][c]) + g[r][2] * Sx[2][c]
        }
    }
    return (Jp, Ja)
}
/// EdgeSE3ProjectXYZ-like: Jpt = -P R (2x3), Jpose = -P [[0,z,-y,1,0,0],[-z,0,x,0,1,0],[y,-x,0,0,0,1]] (2x6)
func se3Jac(_ T: g2o.SE3Quat, _ Xc: Vector3d) -> ([Double], [Double]) {
    let x = T._r.x, y = T._r.y, z = T._r.z, w = T._r.w
    let tx = 2 * x, ty = 2 * y, tz = 2 * z
    let twx = tx * w, twy = ty * w, twz = tz * w, txx = tx * x, txy = ty * x, txz = tz * x, tyy = ty * y, tyz = tz * y, tzz = tz * z
    let R: [[Double]] = [[1 - (tyy + tzz), txy - twz, txz + twy], [txy + twz, 1 - (txx + tzz), tyz - twx], [txz - twy, tyz + twx, 1 - (txx + tyy)]]
    let X = Xc.x, Y = Xc.y, Z = Xc.z
    let P: [[Double]] = [[FX / Z, 0.0, -FX * X / (Z * Z)], [0.0, FY / Z, -FY * Y / (Z * Z)]]
    let S: [[Double]] = [[0.0, Z, -Y, 1.0, 0.0, 0.0], [-Z, 0.0, X, 0.0, 1.0, 0.0], [Y, -X, 0.0, 0.0, 0.0, 1.0]]
    var Jpt = [Double](repeating: 0, count: 6), Jpose = [Double](repeating: 0, count: 12)
    for r in 0..<2 {
        for c in 0..<3 { Jpt[r * 3 + c] = -((P[r][0] * R[0][c] + P[r][1] * R[1][c]) + P[r][2] * R[2][c]) }
        for c in 0..<6 { Jpose[r * 6 + c] = -((P[r][0] * S[0][c] + P[r][1] * S[1][c]) + P[r][2] * S[2][c]) }
    }
    return (Jpt, Jpose)
}
func eye(_ rows: Int, _ cols: Int, _ v: Double) -> [Double] {
    var J = [Double](repeating: 0, count: rows * cols)
    for r in 0..<rows where r < cols { J[r * cols + r] = v }
    return J
}
/// etype 0: (VP, point)
final class TEdgeObsPP: TEdge {
    init() { super.init(dimension: 2, vertexCount: 2) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        let (Jp, Ja) = projectJac(unsafeDowncast(_vertices[0]!, to: TVP.self)._estimate, unsafeDowncast(_vertices[1]!, to: g2o.VertexSBAPointXYZ.self)._estimate)
        setJ(0, Ja, 6); setJ(1, Jp, 3)
    }
    override func computeError() {
        let a = unsafeDowncast(_vertices[0]!, to: TVP.self)._estimate
        let p = unsafeDowncast(_vertices[1]!, to: g2o.VertexSBAPointXYZ.self)._estimate
        let o = project(a, p)
        _error[0] = o.0 - meas[0]
        _error[1] = o.1 - meas[1]
    }
}
/// etype 1: (point, VP)
final class TEdgeObsPQ: TEdge {
    init() { super.init(dimension: 2, vertexCount: 2) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        let (Jp, Ja) = projectJac(unsafeDowncast(_vertices[1]!, to: TVP.self)._estimate, unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)._estimate)
        setJ(0, Jp, 3); setJ(1, Ja, 6)
    }
    override func computeError() {
        let p = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)._estimate
        let a = unsafeDowncast(_vertices[1]!, to: TVP.self)._estimate
        let o = project(a, p)
        _error[0] = o.0 - meas[0]
        _error[1] = o.1 - meas[1]
    }
}
/// etype 2: unary prior on the pose position
final class TEdgeUn: TEdge {
    init() { super.init(dimension: 3, vertexCount: 1) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        setJ(0, eye(3, 6, 1.0), 6)
    }
    override func computeError() {
        let a = unsafeDowncast(_vertices[0]!, to: TVP.self)._estimate
        for i in 0..<3 { _error[i] = a[i] - meas[i] }
    }
}
/// etype 3: multi edge (VP, VP, point)
final class TEdgeTri: TEdge {
    init() { super.init(dimension: 3, vertexCount: 3) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        setJ(0, eye(3, 6, -0.5), 6); setJ(1, eye(3, 6, -0.5), 6); setJ(2, eye(3, 3, 1.0), 3)
    }
    override func computeError() {
        let a = unsafeDowncast(_vertices[0]!, to: TVP.self)._estimate
        let b = unsafeDowncast(_vertices[1]!, to: TVP.self)._estimate
        let p = unsafeDowncast(_vertices[2]!, to: g2o.VertexSBAPointXYZ.self)._estimate
        for i in 0..<3 { _error[i] = p[i] - 0.5 * (a[i] + b[i]) - meas[i] }
    }
}
/// etype 4: curve y - exp(a x^2 + b x + c)
final class TEdgeCurve: TEdge {
    init() { super.init(dimension: 1, vertexCount: 1) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        let v = (_vertices[0]! as! g2o.BaseVertex<[Double]>)._estimate
        let a = v[0], b = v[1], c = v[2]
        let x = meas[0]
        let ex = Foundation.exp(a * x * x + b * x + c)
        setJ(0, [-ex * x * x, -ex * x, -ex], 3)
    }
    override func computeError() {
        let v = (_vertices[0]! as! g2o.BaseVertex<[Double]>)._estimate
        let a = v[0], b = v[1], c = v[2]
        let x = meas[0], y = meas[1]
        _error[0] = y - Foundation.exp(a * x * x + b * x + c)
    }
}
/// etype 5: 2D point-to-point
final class TEdge2D: TEdge {
    init() { super.init(dimension: 2, vertexCount: 2) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        setJ(0, eye(2, 2, -1.0), 2); setJ(1, eye(2, 2, 1.0), 2)
    }
    override func computeError() {
        let a = unsafeDowncast(_vertices[0]!, to: TVPoint2.self)._estimate
        let b = unsafeDowncast(_vertices[1]!, to: TVPoint2.self)._estimate
        for i in 0..<2 { _error[i] = (b[i] - a[i]) - meas[i] }
    }
}
/// etype 6: EdgeSE3ProjectXYZ-like, numeric Jacobian (point, SE3)
final class TEdgeSE3Proj: TEdge {
    init() { super.init(dimension: 2, vertexCount: 2) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        let v1 = unsafeDowncast(_vertices[1]!, to: TVSE3.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let Xc = v1.estimate().map(v2.estimate())
        let (Jpt, Jpose) = se3Jac(v1.estimate(), Xc)
        setJ(0, Jpt, 3); setJ(1, Jpose, 6)
    }
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[1]!, to: TVSE3.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let p = v1.estimate().map(v2.estimate())
        let z = p.z
        _error[0] = meas[0] - (FX * p.x / z + CX)
        _error[1] = meas[1] - (FY * p.y / z + CY)
    }
}
/// etype 7: unary prior on a point
final class TEdgePtPrior: TEdge {
    init() { super.init(dimension: 3, vertexCount: 1) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        setJ(0, eye(3, 3, 1.0), 3)
    }
    override func computeError() {
        let a = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)._estimate
        for i in 0..<3 { _error[i] = a[i] - meas[i] }
    }
}
/// etype 8: EdgeSE3ProjectXYZOnlyPose-like (unary on SE3), meas = (u, v, Xw)
final class TEdgeSE3OnlyPose: TEdge {
    init() { super.init(dimension: 2, vertexCount: 1) }
    override func linearizeOplus() {
        if !analytic { super.linearizeOplus(); return }
        let v1 = unsafeDowncast(_vertices[0]!, to: TVSE3.self)
        let Xc = v1.estimate().map(Vector3d(meas[2], meas[3], meas[4]))
        let (_, Jpose) = se3Jac(v1.estimate(), Xc)
        setJ(0, Jpose, 6)
    }
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[0]!, to: TVSE3.self)
        let p = v1.estimate().map(Vector3d(meas[2], meas[3], meas[4]))
        let z = p.z
        _error[0] = meas[0] - (FX * p.x / z + CX)
        _error[1] = meas[1] - (FY * p.y / z + CY)
    }
}

// MARK: - problems

struct VRec { var type = 0, id = 0, fixed = 0, marg = 0; var est: [Double] = [] }
struct ERec { var type = 0; var vids: [Int] = []; var level = 0, huber = 0; var delta = 0.0; var meas: [Double] = []; var D = 0; var info: [Double] = [] }
struct Scen {
    var name = ""
    var kind = 0, alg = 0, bs = 0, ls = 0
    var userLambda = 0.0
    var iters = 0, level = 0, stop = 0, noinit = 0, iters2 = 0, numjac = 0
    var removeEdges: [Int] = [], removeVertices: [Int] = []
    var V: [VRec] = [], E: [ERec] = []
}

func hexD(_ s: Substring) -> Double {
    guard let v = Double(String(s)) else { fatalError("bad double \(s)") }
    return v
}

func readProblems(_ path: String) -> [Scen] {
    guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { fatalError("cannot read \(path)") }
    var out: [Scen] = []
    var cur = Scen()
    for line in text.split(separator: "\n") {
        let t = line.split(separator: " ")
        switch t[0] {
        case "S":
            cur = Scen()
            cur.name = String(t[1]); cur.kind = Int(t[2])!; cur.alg = Int(t[3])!; cur.bs = Int(t[4])!; cur.ls = Int(t[5])!
            cur.userLambda = hexD(t[6]); cur.iters = Int(t[7])!; cur.level = Int(t[8])!; cur.stop = Int(t[9])!; cur.noinit = Int(t[10])!; cur.iters2 = Int(t[11])!; cur.numjac = Int(t[12])!
        case "RE":
            cur.removeEdges = t.dropFirst(2).map { Int($0)! }
        case "RV":
            cur.removeVertices = t.dropFirst(2).map { Int($0)! }
        case "V":
            var v = VRec(); v.type = Int(t[1])!; v.id = Int(t[2])!; v.fixed = Int(t[3])!; v.marg = Int(t[4])!
            let n = Int(t[5])!
            v.est = (0..<n).map { hexD(t[6 + $0]) }
            cur.V.append(v)
        case "E":
            var e = ERec(); e.type = Int(t[1])!
            let nv = Int(t[2])!
            var k = 3
            e.vids = (0..<nv).map { Int(t[k + $0])! }; k += nv
            e.level = Int(t[k])!; e.huber = Int(t[k + 1])!; e.delta = hexD(t[k + 2]); k += 3
            let nm = Int(t[k])!; k += 1
            e.meas = (0..<nm).map { hexD(t[k + $0]) }; k += nm
            e.D = Int(t[k])!; k += 1
            e.info = (0..<(e.D * e.D)).map { hexD(t[k + $0]) }
            cur.E.append(e)
        case "X":
            out.append(cur)
        default:
            fatalError("bad line \(line)")
        }
    }
    return out
}

// MARK: - building and running (as oracle.cpp)

struct Built {
    let opt: g2o.SparseOptimizer
    let alg: g2o.OptimizationAlgorithm
    var edges: [g2o.Edge?]
    let stopFlag: BoolRef
}

func build(_ s: Scen) -> Built {
    let opt = g2o.SparseOptimizer()
    let ls: g2o.LinearSolver = s.ls == 0 ? g2o.LinearSolverDense() : g2o.LinearSolverEigen()
    let solver: g2o.BlockSolver = s.bs == 0 ? g2o.BlockSolver_6_3(ls) : g2o.BlockSolverX(ls)
    let alg: g2o.OptimizationAlgorithm
    if s.alg == 0 {
        let l = g2o.OptimizationAlgorithmLevenberg(solver)
        if s.userLambda > 0 { l.setUserLambdaInit(s.userLambda) }
        alg = l
    } else {
        alg = g2o.OptimizationAlgorithmGaussNewton(solver)
    }
    opt.setAlgorithm(alg)
    let stop = BoolRef(s.stop != 0)
    if s.stop != 0 { opt.setForceStopFlag(stop) }
    for v in s.V {
        let ov: g2o.Vertex
        switch v.type {
        case 0: let x = TVP(); x.setEstimate(v.est); ov = x
        case 1: let x = g2o.VertexSBAPointXYZ(); x.setEstimate(Vector3d(v.est[0], v.est[1], v.est[2])); ov = x
        case 2: let x = TVCurve(); x.setEstimate(v.est); ov = x
        case 3: let x = TVPoint2(); x.setEstimate(v.est); ov = x
        case 5: let x = TVCurveFix(); x.setEstimate(v.est); ov = x
        case 4:
            let x = TVSE3()
            var q = g2o.SE3Quat()  // the stored (already normalised) values, set directly
            q._r = Quaterniond(w: v.est[3], x: v.est[0], y: v.est[1], z: v.est[2])
            q._t = Vector3d(v.est[4], v.est[5], v.est[6])
            x.setEstimate(q); ov = x
        default: fatalError("vtype")
        }
        ov.setId(v.id); ov.setFixed(v.fixed != 0); ov.setMarginalized(v.marg != 0)
        opt.addVertex(ov)
    }
    var edges: [g2o.Edge?] = []
    for r in s.E {
        let e: TEdge
        switch r.type {
        case 0: e = TEdgeObsPP()
        case 1: e = TEdgeObsPQ()
        case 2: e = TEdgeUn()
        case 3: e = TEdgeTri()
        case 4: e = TEdgeCurve()
        case 5: e = TEdge2D()
        case 6: e = TEdgeSE3Proj()
        case 7: e = TEdgePtPrior()
        case 8: e = TEdgeSE3OnlyPose()
        default: fatalError("etype")
        }
        e.meas = r.meas
        e.analytic = s.numjac == 0
        for k in 0..<r.vids.count { e.setVertex(k, opt.vertex(r.vids[k])!) }
        var info = MatrixXd(r.D, r.D)
        for k in 0..<(r.D * r.D) { info.data[k] = r.info[k] }
        e.setInformation(info)
        if r.huber != 0 { let rk = g2o.RobustKernelHuber(); rk.setDelta(r.delta); e.setRobustKernel(rk) }
        e.setLevel(r.level)
        opt.addEdge(e)
        edges.append(e)
    }
    return Built(opt: opt, alg: alg, edges: edges, stopFlag: stop)
}

func hx(_ v: Double) -> String {
    if v.isNaN { return "nan" }
    if v.isInfinite { return v < 0 ? "-inf" : "inf" }
    return String(format: "%a", v)
}

func estimateValues(_ v: g2o.Vertex, _ type: Int) -> [Double] {
    switch type {
    case 0, 2, 3, 5: return (v as! g2o.BaseVertex<[Double]>).estimate()
    case 1: let e = (v as! g2o.VertexSBAPointXYZ).estimate(); return [e.x, e.y, e.z]
    case 4:
        let q = (v as! TVSE3).estimate()
        return [q._r.x, q._r.y, q._r.z, q._r.w, q._t.x, q._t.y, q._t.z]
    default: fatalError("vtype")
    }
}

func dumpEstimates(_ out: inout [String], _ tag: String, _ opt: g2o.SparseOptimizer, _ s: Scen, _ removed: [Int]) {
    for v in s.V where !removed.contains(v.id) {
        let ov = opt.vertex(v.id)!
        out.append(([tag, String(v.id)] + estimateValues(ov, v.type).map(hx)).joined(separator: " "))
    }
}

func dumpEdgeChi2(_ out: inout [String], _ tag: String, _ opt: g2o.SparseOptimizer, _ edges: [g2o.Edge?]) {
    let active = opt.activeEdges()
    for k in 0..<edges.count {
        guard let e = edges[k] else { continue }
        if active.contains(where: { $0 === e }) { out.append("\(tag) \(k) \(hx(e.chi2()))") }
    }
}

func resultCode(_ r: g2o.SolverResult) -> Int {
    switch r { case .OK: return 1; case .Terminate: return 2; case .Fail: return -1 }
}

func runScen(_ s: Scen) -> [String] {
    var out: [String] = ["S \(s.name)"]
    if s.kind == 0 {
        // ---- traced run
        do {
            let b = build(s)
            let initOK = s.noinit != 0 ? false : b.opt.initializeOptimization(s.level)
            out.append("TI \(initOK ? 1 : 0) \(b.opt.activeVertices().count) \(b.opt.activeEdges().count)")
            var ret: Int
            if b.opt.indexMapping().count == 0 {
                ret = -1
            } else {
                var ok = b.alg.initialize(false)
                var cj = 0
                var result = g2o.SolverResult.OK
                var i = 0
                while i < s.iters && !b.opt.terminate() && ok {
                    result = b.alg.solve(i, false)
                    ok = (result == .OK)
                    b.opt.computeActiveErrors()
                    let chi = b.opt.activeRobustChi2()
                    var lam = 0.0, lit = 0
                    if let l = b.alg as? g2o.OptimizationAlgorithmLevenberg { lam = l.currentLambda(); lit = l.levenbergIteration() }
                    out.append("T \(i) \(resultCode(result)) \(hx(chi)) \(hx(lam)) \(lit)")
                    // the solver's b (gradient of the last buildSystem) and x (step of the last trial)
                    let sv = b.alg.solver
                    out.append((["TB"] + (0..<sv.vectorSize()).map { hx(sv.b()[$0]) }).joined(separator: " "))
                    out.append((["TX"] + (0..<sv.vectorSize()).map { hx(sv.x()[$0]) }).joined(separator: " "))
                    cj += 1
                    i += 1
                }
                ret = result == .Fail ? 0 : cj
            }
            out.append("TR \(ret)")
            dumpEstimates(&out, "TE", b.opt, s, [])
            b.opt.clear()
        }
        // ---- plain run
        do {
            var b = build(s)
            if s.noinit == 0 { b.opt.initializeOptimization(s.level) }
            let ret = b.opt.optimize(s.iters)
            out.append("P \(ret)")
            dumpEstimates(&out, "PE", b.opt, s, [])
            if s.noinit == 0 {
                dumpEdgeChi2(&out, "PC", b.opt, b.edges)
                b.opt.computeActiveErrors()
                out.append("PX \(hx(b.opt.activeChi2())) \(hx(b.opt.activeRobustChi2()))")
            }
            if s.iters2 > 0 {
                for k in s.removeEdges {
                    let r = b.opt.removeEdge(b.edges[k]!)
                    b.edges[k] = nil
                    out.append("QRE \(k) \(r ? 1 : 0)")
                }
                for id in s.removeVertices {
                    let v = b.opt.vertex(id)!
                    for k in 0..<b.edges.count {
                        guard let e = b.edges[k] else { continue }
                        if e._vertices.contains(where: { $0 === v }) { b.edges[k] = nil }
                    }
                    let r = b.opt.removeVertex(v)
                    out.append("QRV \(id) \(r ? 1 : 0)")
                }
                let ret0 = b.opt.optimize(s.iters2)
                out.append("Q0 \(ret0)")
                let ok = b.opt.initializeOptimization(s.level)
                out.append("QI \(ok ? 1 : 0) \(b.opt.activeVertices().count) \(b.opt.activeEdges().count)")
                let ret2 = b.opt.optimize(s.iters2)
                out.append("Q \(ret2)")
                dumpEstimates(&out, "QE", b.opt, s, s.removeVertices)
                dumpEdgeChi2(&out, "QC", b.opt, b.edges)
            }
            b.opt.clear()
        }
    } else {
        // ---- PoseOptimization-like rounds
        let b = build(s)
        let vSE3 = b.opt.vertex(s.V[0].id) as! TVSE3
        let initial = vSE3.estimate()
        let chi2Mono: [Float] = [5.991, 5.991, 5.991, 5.991]
        let its = [10, 10, 10, 10]
        var outlier = [Bool](repeating: false, count: b.edges.count)
        for it in 0..<4 {
            vSE3.setEstimate(initial)
            b.opt.initializeOptimization(0)
            let ret = b.opt.optimize(its[it])
            var nBad = 0
            for i in 0..<b.edges.count {
                let e = b.edges[i]!
                if outlier[i] { e.computeError() }
                let chi2 = Float(e.chi2())
                if chi2 > chi2Mono[it] { outlier[i] = true; e.setLevel(1); nBad += 1 } else { outlier[i] = false; e.setLevel(0) }
                if it == 2 { e.setRobustKernel(nil) }
            }
            out.append("R \(it) \(ret) \(nBad)")
            dumpEstimates(&out, "RE", b.opt, s, [])
            out.append("RO" + outlier.map { $0 ? "1" : "0" }.joined())
            if b.opt.edges().count < 10 { break }
        }
        b.opt.clear()
    }
    out.append("END")
    return out
}

// MARK: - comparison

func parseNum(_ s: Substring) -> Double? {
    if s.contains("0x") || s == "inf" || s == "-inf" || s == "nan" {
        if s == "inf" { return .infinity }
        if s == "-inf" { return -.infinity }
        if s == "nan" { return .nan }
        return Double(String(s))
    }
    return nil
}

struct Stats {
    var maxRel: [String: Double] = [:]
    var nums = 0, identical = 0
    var structural: [String] = []
}

/// Relative difference with a floor for the denominator.
func relDiff(_ a: Double, _ b: Double, _ floor: Double) -> Double {
    if a.bitPattern == b.bitPattern { return 0 }
    if a.isNaN && b.isNaN { return 0 }
    if a.isInfinite || b.isInfinite { return a == b ? 0 : .infinity }
    return abs(a - b) / max(abs(a), abs(b), floor)
}

/// Compares the oracle's and the Swift lines of one problem, up to (excluding) line `limit`.
/// Integer fields must be identical. Numbers by category:
///   T.chi2 / T.lambda: relative;
///   TB / TX (the solver's b and x) of the first iteration: normwise relative per line. Later b / x
///   lines are information only ("late"): near convergence b = J^T Omega e is a sum of terms that
///   cancel, so its rounding error relative to |b| grows as |b| shrinks (1e-17 in the first
///   iteration, ~1e-9 by iteration 9 in the BA problems while chi2 and the estimates agree to
///   1e-14); the iteration's outcome is checked through chi2, lambda and the estimates;
///   estimates (TE / PE / QE / RE): normwise relative per vertex, denominator at least 1e-6;
///   per-edge chi2 (PC / QC): |a - b| / max(|a|, |b|, 1) (a small chi2 comes from a residual that
///   is a difference of nearly equal numbers, so it is compared in absolute terms below 1);
///   activeChi2 / activeRobustChi2 totals (PX): relative.
func compare(_ ora: [String], _ sw: [String], limit: Int = Int.max) -> Stats {
    var st = Stats()
    var iter = -1
    let n = min(ora.count, sw.count, limit)
    if limit == Int.max && ora.count != sw.count { st.structural.append("line count \(ora.count) vs \(sw.count)") }
    for k in 0..<n {
        let a = ora[k].split(separator: " "), b = sw[k].split(separator: " ")
        if a.count != b.count || a[0] != b[0] {
            st.structural.append("line \(k): '\(ora[k].prefix(60))' vs '\(sw[k].prefix(60))'")
            break
        }
        let tag = String(a[0])
        if tag == "T" { iter = Int(a[1]) ?? iter }
        var lineMaxDiff = 0.0, lineMaxAbs = 0.0
        for j in 1..<a.count {
            let na = parseNum(a[j]), nb = parseNum(b[j])
            if let x = na, let y = nb {
                st.nums += 1
                if x.bitPattern == y.bitPattern || (x.isNaN && y.isNaN) { st.identical += 1 }
                switch tag {
                case "T":
                    let cat = j == 3 ? "T.chi2" : "T.lambda"
                    st.maxRel[cat] = max(st.maxRel[cat] ?? 0, relDiff(x, y, 1e-300))
                case "PC", "QC":
                    st.maxRel[tag] = max(st.maxRel[tag] ?? 0, relDiff(x, y, 1.0))
                case "PX":
                    st.maxRel[tag] = max(st.maxRel[tag] ?? 0, relDiff(x, y, 1e-300))
                default:
                    if x.bitPattern != y.bitPattern { lineMaxDiff = max(lineMaxDiff, x.isFinite && y.isFinite ? abs(x - y) : .infinity) }
                    lineMaxAbs = max(lineMaxAbs, abs(x), abs(y))
                }
            } else if a[j] != b[j] {
                st.structural.append("line \(k) field \(j): '\(ora[k])' vs '\(sw[k])'")
            }
        }
        if tag == "TB" || tag == "TX" || tag == "TE" || tag == "PE" || tag == "QE" || tag == "RE" {
            let floor = (tag == "TB" || tag == "TX") ? 1e-300 : 1e-6
            let d = lineMaxDiff == 0 ? 0 : lineMaxDiff / max(lineMaxAbs, floor)
            let cat = (tag == "TB" || tag == "TX") && iter > 0 ? "late" : tag
            st.maxRel[cat] = max(st.maxRel[cat] ?? 0, d)
        }
    }
    return st
}

// MARK: - main

let args = CommandLine.arguments
guard args.count >= 2 else {
    print("usage: solver_check <dir with problems.txt and oracle_results.txt>")
    exit(2)
}
let dir = args[1]
let problems = readProblems(dir + "/problems.txt")
guard let oracleText = try? String(contentsOfFile: dir + "/oracle_results.txt", encoding: .utf8) else { fatalError("no oracle_results.txt") }
var oracleBlocks: [String: [String]] = [:]
var orderNames: [String] = []
do {
    var cur: [String] = []
    var name = ""
    for l in oracleText.split(separator: "\n") {
        let s = String(l)
        if s.hasPrefix("S ") { name = String(s.dropFirst(2)); cur = [s] } else { cur.append(s) }
        if s == "END" { oracleBlocks[name] = cur; orderNames.append(name) }
    }
}

var allText = ""
var failures = 0

// ---- micro checks, bit-exact: BaseEdge::chi2 per error dimension, the landmark inverses
do {
    guard let microText = try? String(contentsOfFile: dir + "/micro.txt", encoding: .utf8) else { fatalError("no micro.txt") }
    var chiCount: [Int: (Int, Int)] = [:]
    var invFixed = (0, 0), invDyn = (0, 0)
    for l in microText.split(separator: "\n") {
        let t = l.split(separator: " ")
        if t[0] == "MC" {
            let D = Int(t[1])!
            let e = (0..<D).map { hexD(t[2 + $0]) }
            let om = (0..<(D * D)).map { hexD(t[2 + D + $0]) }
            let expect = hexD(t[2 + D + D * D])
            let got = g2o.eigenChi2(D, e, om)
            var c = chiCount[D] ?? (0, 0)
            c.0 += 1
            if got.bitPattern == expect.bitPattern { c.1 += 1 }
            chiCount[D] = c
        } else if t[0] == "MI" {
            let m = (0..<9).map { hexD(t[1 + $0]) }
            let fixedC = (0..<9).map { hexD(t[10 + $0]) }
            let dynC = (0..<9).map { hexD(t[19 + $0]) }
            var outF = [Double](repeating: 0, count: 9), outD = [Double](repeating: 0, count: 9)
            g2o.eigenInverse3x3Fixed(m, &outF)
            g2o.eigenInverseDynamic(m, 3, &outD)
            invFixed.0 += 1; invDyn.0 += 1
            if zip(outF, fixedC).allSatisfy({ $0.bitPattern == $1.bitPattern }) { invFixed.1 += 1 }
            if zip(outD, dynC).allSatisfy({ $0.bitPattern == $1.bitPattern }) { invDyn.1 += 1 }
        }
    }
    var line = "micro (bit-exact): chi2"
    var ok = true
    for D in chiCount.keys.sorted() {
        let c = chiCount[D]!
        line += " D=\(D) \(c.1)/\(c.0)"
        if c.0 != c.1 { ok = false }
    }
    line += "; Matrix3d::inverse \(invFixed.1)/\(invFixed.0); MatrixXd::inverse (3x3) \(invDyn.1)/\(invDyn.0)"
    if invFixed.0 != invFixed.1 || invDyn.0 != invDyn.1 { ok = false }
    print(line + (ok ? "  PASS" : "  FAIL"))
    if !ok { failures += 1 }
}
print(String(format: "%-28@ %-6@ %5@ %9@ %9@ %9@ %9@ %9@ %9@ %9@ %9@  %@", "problem" as NSString, "tol" as NSString, "iters" as NSString,
             "T.chi2" as NSString, "T.lambda" as NSString, "b,x it0" as NSString, "estimate" as NSString, "edgechi2" as NSString, "totals" as NSString,
             "b,x late" as NSString,
             "identic%" as NSString, "result" as NSString))
for s in problems {
    let t0 = Date()
    let lines = runScen(s)
    let dt = Date().timeIntervalSince(t0)
    allText += lines.joined(separator: "\n") + "\n"
    guard let ora = oracleBlocks[s.name] else { print("\(s.name): no oracle block"); failures += 1; continue }
    // numeric-Jacobian problems: only the first iteration (identical inputs) is held to the
    // tolerance; afterwards central differences with delta = 1e-9 turn every rounding difference
    // of the error (~1 ulp) into a Jacobian difference of ~|e| 1e-16 / 2e-9, i.e. ~1e-7 relative,
    // so the rest of the run is shown for information only.
    var limit = Int.max
    if s.numjac != 0, let firstTX = ora.firstIndex(where: { $0.hasPrefix("TX") }) { limit = firstTX + 1 }
    let st = compare(ora, lines, limit: limit)
    let full = limit == Int.max ? st : compare(ora, lines)
    let tol = s.ls == 0 ? 1e-9 : 1e-6
    func worstOf(_ st: Stats) -> (Double, Double, Double, Double, Double, Double, Double, Double) {
        let est = max(st.maxRel["TE"] ?? 0, st.maxRel["PE"] ?? 0, st.maxRel["QE"] ?? 0, st.maxRel["RE"] ?? 0)
        let ech = max(st.maxRel["PC"] ?? 0, st.maxRel["QC"] ?? 0)
        let tot = st.maxRel["PX"] ?? 0
        let tchi = st.maxRel["T.chi2"] ?? 0, tlam = st.maxRel["T.lambda"] ?? 0
        let bx = max(st.maxRel["TB"] ?? 0, st.maxRel["TX"] ?? 0)
        return (tchi, tlam, bx, est, ech, tot, max(est, ech, tot, tchi, tlam, bx), st.maxRel["late"] ?? 0)
    }
    let w = worstOf(st), wf = worstOf(full)
    let pass = st.structural.isEmpty && w.6 <= tol
    if !pass { failures += 1 }
    let iterLines = lines.filter { $0.hasPrefix("T ") }.count
    print(String(format: "%-28@ %-6@ %5d %9.1e %9.1e %9.1e %9.1e %9.1e %9.1e %9.1e %8.1f%%  %@ (%.2fs)", s.name as NSString,
                 (s.ls == 0 ? "1e-9" : "1e-6") as NSString, iterLines, wf.0, wf.1, wf.2, wf.3, wf.4, wf.5, wf.7,
                 full.nums > 0 ? 100.0 * Double(full.identical) / Double(full.nums) : 100.0,
                 (pass ? "PASS" : "FAIL") as NSString, dt))
    if limit != Int.max {
        print(String(format: "    numeric Jacobian: first iteration (checked) T.chi2 %.1e  T.lambda %.1e  b/x %.1e; whole run (information) above, %d structural differences",
                     w.0, w.1, w.2, full.structural.count))
    }
    for m in st.structural.prefix(5) { print("    structural: \(m)") }
}
try? allText.write(toFile: dir + "/swift_results.txt", atomically: true, encoding: .utf8)
print(failures == 0 ? "ALL PASS (\(problems.count) problems)" : "\(failures) of \(problems.count) problems FAIL")
exit(failures == 0 ? 0 : 1)
