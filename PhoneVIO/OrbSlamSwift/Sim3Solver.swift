//
//  Sim3Solver.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's Sim3Solver (src/Sim3Solver.cc, include/Sim3Solver.h, commit 4452a3c):
//  the constructor, SetRansacParameters, iterate (both overloads), find, ComputeCentroid,
//  ComputeSim3 (Horn's closed form with the quaternion from the largest eigenvector of N),
//  CheckInliers, Project, FromCameraToImage, GetEstimated*.
//  Changes: KeyFrame / MapPoint references instead of pointers; the samples are drawn with
//  DUtils::Random::RandomInt as in the C++. The eigen decomposition of the 4x4 N
//  (Eigen::EigenSolver<Matrix4f>, a general real solver) is ported operation by operation from
//  Eigen 3.4.0 (sim3EigenSolver4f: Hessenberg reduction, Francis double-shift QR, back-substitution,
//  normalisation; an exception to PORTING.md section 3, because LAPACK sgeev's eigenvector moved the
//  rotation by up to 8e-5). Only a 2x2 block with complex eigenvalues in the real Schur form is not
//  ported (the symmetric N does not produce one in practice); there LAPACK sgeev is used.
//  The Eigen expressions are evaluated in Eigen's order (3x3 products via lieMatMul, the double
//  scalar of `2*ang*vec` and `(1.0/ms12i)*R` is rounded to float as Eigen does when it promotes a
//  double scalar to a float matrix, the 9-element array sums in the order of the compiled library).
//  ComputeSim3's numerical core is the free function sim3ComputeCore so that it can be tested
//  without key frames. The debug print of `abs(nom-cvnom)` (cv::Mat dot of Converter::toCvMat) is
//  dropped: it only prints. The uninitialised `bestSim3` of the bConverge overload is the identity here.
//  Verified bit for bit against the original C++ (scripts/oss_check/geometry-solvers: 24 key-frame
//  pairs on real keypoints with a known Sim3, fixed and free scale, outliers): the constructor data,
//  every iterate call (flags, counts, inliers, T12, estimates), find(), and ComputeCentroid /
//  ComputeSim3 / CheckInliers on 720 samples; sim3EigenSolver4f also on 20000 random symmetric and
//  Horn-type matrices (Hessenberg form, Q, T, U, eigenvalues, eigenvectors).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (EigenSolver, RealSchur, HessenbergDecomposition, Householder reflections, Givens
//  rotations): MPL 2.0, Copyright (C) 2008-2010 Gael Guennebaud, Jitse Niesen, Benoit Jacob and others.
//

import Foundation
import simd

final class Sim3Solver {
    var mpKF1: KeyFrame
    var mpKF2: KeyFrame
    var mvX3Dc1: [Vector3f] = []
    var mvX3Dc2: [Vector3f] = []
    var mvpMapPoints1: [MapPoint] = []
    var mvpMapPoints2: [MapPoint] = []
    var mvpMatches12: [MapPoint?] = []
    var mvnIndices1: [Int] = []
    var mvSigmaSquare1: [Int] = []
    var mvSigmaSquare2: [Int] = []
    /// std::vector<size_t> in the C++ (the float max errors are truncated to integers).
    var mvnMaxError1: [Int] = []
    var mvnMaxError2: [Int] = []
    var N: Int = 0
    var mN1: Int = 0

    // Current Estimation
    var mR12i = Matrix3f.identity
    var mt12i = Vector3f(repeating: 0)
    var ms12i: Float = 1
    var mT12i = Matrix4f.identity
    var mT21i = Matrix4f.identity
    var mvbInliersi: [Bool] = []
    var mnInliersi: Int = 0

    // Current Ransac State
    var mnIterations: Int = 0
    var mvbBestInliers: [Bool] = []
    var mnBestInliers: Int = 0
    var mBestT12 = Matrix4f.identity
    var mBestRotation = Matrix3f.identity
    var mBestTranslation = Vector3f(repeating: 0)
    var mBestScale: Float = 1

    var mbFixScale: Bool
    var mvAllIndices: [Int] = []
    var mvP1im1: [Vector2f] = []
    var mvP2im2: [Vector2f] = []

    var mRansacProb: Double = 0.99
    var mRansacMinInliers: Int = 6
    var mRansacMaxIts: Int = 300
    var mTh: Float = 0
    var mSigma2: Float = 0
    var pCamera1: GeometricCamera?
    var pCamera2: GeometricCamera?

    /// Sim3Solver(pKF1, pKF2, vpMatched12, bFixScale, vpKeyFrameMatchedMP)
    init(_ pKF1: KeyFrame, _ pKF2: KeyFrame, _ vpMatched12: [MapPoint?], _ bFixScale: Bool = true,
         _ vpKeyFrameMatchedMP: [KeyFrame?] = []) {
        mpKF1 = pKF1
        mpKF2 = pKF2
        mbFixScale = bFixScale
        mnIterations = 0
        mnBestInliers = 0
        pCamera1 = pKF1.mpCamera
        pCamera2 = pKF2.mpCamera

        // As in the C++: bDifferentKFs is true only when the vector is empty (then it holds pKF2
        // everywhere), so the per-match keyframes are never used.
        var bDifferentKFs = false
        var vpKeyFrameMatchedMP = vpKeyFrameMatchedMP
        if vpKeyFrameMatchedMP.isEmpty {
            bDifferentKFs = true
            vpKeyFrameMatchedMP = [KeyFrame?](repeating: pKF2, count: vpMatched12.count)
        }

        let vpKeyFrameMP1 = pKF1.GetMapPointMatches()

        mN1 = vpMatched12.count

        mvpMatches12 = vpMatched12

        let Rcw1 = pKF1.GetRotation()
        let tcw1 = pKF1.GetTranslation()
        let Rcw2 = pKF2.GetRotation()
        let tcw2 = pKF2.GetTranslation()

        var idx = 0

        var pKFm = pKF2 // Default variable
        for i1 in 0..<mN1 {
            if let pMP2 = vpMatched12[i1] {
                guard let pMP1 = vpKeyFrameMP1[i1] else { continue }

                if pMP1.isBad() || pMP2.isBad() { continue }

                if bDifferentKFs { pKFm = vpKeyFrameMatchedMP[i1]! }

                let indexKF1 = pMP1.GetIndexInKeyFrame(pKF1).0
                let indexKF2 = pMP2.GetIndexInKeyFrame(pKFm).0

                if indexKF1 < 0 || indexKF2 < 0 { continue }

                let kp1 = pKF1.mvKeysUn[indexKF1]
                let kp2 = pKFm.mvKeysUn[indexKF2]

                let sigmaSquare1 = pKF1.mvLevelSigma2[kp1.octave]
                let sigmaSquare2 = pKFm.mvLevelSigma2[kp2.octave]

                // std::vector<size_t>::push_back(double): truncation
                mvnMaxError1.append(cppInt(9.210 * Double(sigmaSquare1)))
                mvnMaxError2.append(cppInt(9.210 * Double(sigmaSquare2)))

                mvpMapPoints1.append(pMP1)
                mvpMapPoints2.append(pMP2)
                mvnIndices1.append(i1)

                let X3D1w = pMP1.GetWorldPos()
                mvX3Dc1.append(lieMatMul(Rcw1, X3D1w) + tcw1)

                let X3D2w = pMP2.GetWorldPos()
                mvX3Dc2.append(lieMatMul(Rcw2, X3D2w) + tcw2)

                mvAllIndices.append(idx)
                idx += 1
            }
        }

        FromCameraToImage(mvX3Dc1, &mvP1im1, pCamera1!)
        FromCameraToImage(mvX3Dc2, &mvP2im2, pCamera2!)

        SetRansacParameters()
    }

    /// Sim3Solver::SetRansacParameters
    func SetRansacParameters(_ probability: Double = 0.99, _ minInliers: Int = 6, _ maxIterations: Int = 300) {
        mRansacProb = probability
        mRansacMinInliers = minInliers
        mRansacMaxIts = maxIterations

        N = mvpMapPoints1.count // number of correspondences

        mvbInliersi = [Bool](repeating: false, count: N)

        // Adjust Parameters according to number of correspondences
        let epsilon = Float(mRansacMinInliers) / Float(N)

        // Set RANSAC iterations according to probability, epsilon, and max iterations
        var nIterations: Int

        if mRansacMinInliers == N {
            nIterations = 1
        } else {
            // std::pow(float, int) promotes to double
            nIterations = cppInt(ceil(log(1 - mRansacProb) / log(1 - pow(Double(epsilon), 3.0))))
        }

        mRansacMaxIts = max(1, min(nIterations, mRansacMaxIts))

        mnIterations = 0
    }

    /// Sim3Solver::find
    func find(_ vbInliers12: inout [Bool], _ nInliers: inout Int) -> Matrix4f {
        var bFlag = false
        return iterate(mRansacMaxIts, &bFlag, &vbInliers12, &nInliers)
    }

    /// The minimal set of 3 points of one RANSAC iteration (shared by both iterate overloads).
    private func drawSample(_ P3Dc1i: inout Matrix3f, _ P3Dc2i: inout Matrix3f) {
        var vAvailableIndices = mvAllIndices
        // Get min set of points
        for i in 0..<3 {
            let randi = DUtils.Random.RandomInt(0, vAvailableIndices.count - 1)

            let idx = vAvailableIndices[randi]

            P3Dc1i[i] = mvX3Dc1[idx]
            P3Dc2i[i] = mvX3Dc2[idx]

            vAvailableIndices[randi] = vAvailableIndices[vAvailableIndices.count - 1]
            vAvailableIndices.removeLast()
        }
    }

    /// Sim3Solver::iterate(nIterations, bNoMore, vbInliers, nInliers)
    func iterate(_ nIterations: Int, _ bNoMore: inout Bool, _ vbInliers: inout [Bool], _ nInliers: inout Int) -> Matrix4f {
        bNoMore = false
        vbInliers = [Bool](repeating: false, count: mN1)
        nInliers = 0

        if N < mRansacMinInliers {
            bNoMore = true
            return Matrix4f.identity
        }

        var P3Dc1i = Matrix3f()
        var P3Dc2i = Matrix3f()

        var nCurrentIterations = 0
        while mnIterations < mRansacMaxIts && nCurrentIterations < nIterations {
            nCurrentIterations += 1
            mnIterations += 1

            drawSample(&P3Dc1i, &P3Dc2i)

            ComputeSim3(P3Dc1i, P3Dc2i)

            CheckInliers()

            if mnInliersi >= mnBestInliers {
                mvbBestInliers = mvbInliersi
                mnBestInliers = mnInliersi
                mBestT12 = mT12i
                mBestRotation = mR12i
                mBestTranslation = mt12i
                mBestScale = ms12i

                if mnInliersi > mRansacMinInliers {
                    nInliers = mnInliersi
                    for i in 0..<N where mvbInliersi[i] {
                        vbInliers[mvnIndices1[i]] = true
                    }
                    return mBestT12
                }
            }
        }

        if mnIterations >= mRansacMaxIts { bNoMore = true }

        return Matrix4f.identity
    }

    /// Sim3Solver::iterate(nIterations, bNoMore, vbInliers, nInliers, bConverge)
    func iterate(_ nIterations: Int, _ bNoMore: inout Bool, _ vbInliers: inout [Bool], _ nInliers: inout Int,
                 _ bConverge: inout Bool) -> Matrix4f {
        bNoMore = false
        bConverge = false
        vbInliers = [Bool](repeating: false, count: mN1)
        nInliers = 0

        if N < mRansacMinInliers {
            bNoMore = true
            return Matrix4f.identity
        }

        var P3Dc1i = Matrix3f()
        var P3Dc2i = Matrix3f()

        var nCurrentIterations = 0

        // uninitialised in the C++ (returned as is if no iteration improves): identity here
        var bestSim3 = Matrix4f.identity

        while mnIterations < mRansacMaxIts && nCurrentIterations < nIterations {
            nCurrentIterations += 1
            mnIterations += 1

            drawSample(&P3Dc1i, &P3Dc2i)

            ComputeSim3(P3Dc1i, P3Dc2i)

            CheckInliers()

            if mnInliersi >= mnBestInliers {
                mvbBestInliers = mvbInliersi
                mnBestInliers = mnInliersi
                mBestT12 = mT12i
                mBestRotation = mR12i
                mBestTranslation = mt12i
                mBestScale = ms12i

                if mnInliersi > mRansacMinInliers {
                    nInliers = mnInliersi
                    for i in 0..<N where mvbInliersi[i] {
                        vbInliers[mvnIndices1[i]] = true
                    }
                    bConverge = true
                    return mBestT12
                } else {
                    bestSim3 = mBestT12
                }
            }
        }

        if mnIterations >= mRansacMaxIts { bNoMore = true }

        return bestSim3
    }

    func GetEstimatedTransformation() -> Matrix4f { mBestT12 }
    func GetEstimatedRotation() -> Matrix3f { mBestRotation }
    func GetEstimatedTranslation() -> Vector3f { mBestTranslation }
    func GetEstimatedScale() -> Float { mBestScale }

    /// Sim3Solver::ComputeCentroid
    func ComputeCentroid(_ P: Matrix3f, _ Pr: inout Matrix3f, _ C: inout Vector3f) {
        sim3ComputeCentroid(P, &Pr, &C)
    }

    /// Sim3Solver::ComputeSim3 (through sim3ComputeCore)
    func ComputeSim3(_ P1: Matrix3f, _ P2: Matrix3f) {
        let r = sim3ComputeCore(P1, P2, mbFixScale)
        mR12i = r.R12
        ms12i = r.s12
        mt12i = r.t12
        mT12i = r.T12
        mT21i = r.T21
    }

    /// Sim3Solver::CheckInliers
    func CheckInliers() {
        var vP1im2: [Vector2f] = [], vP2im1: [Vector2f] = []
        Project(mvX3Dc2, &vP2im1, mT12i, pCamera1!)
        Project(mvX3Dc1, &vP1im2, mT21i, pCamera2!)

        mnInliersi = 0

        for i in 0..<mvP1im1.count {
            let dist1 = mvP1im1[i] - vP2im1[i]
            let dist2 = vP1im2[i] - mvP2im2[i]

            // Eigen dot of two 2-vectors: x*x + y*y (packet product, no fma)
            let err1 = dist1.x * dist1.x + dist1.y * dist1.y
            let err2 = dist2.x * dist2.x + dist2.y * dist2.y

            // float < size_t: the size_t converts to float
            if err1 < Float(mvnMaxError1[i]) && err2 < Float(mvnMaxError2[i]) {
                mvbInliersi[i] = true
                mnInliersi += 1
            } else {
                mvbInliersi[i] = false
            }
        }
    }

    /// Sim3Solver::Project
    func Project(_ vP3Dw: [Vector3f], _ vP2D: inout [Vector2f], _ Tcw: Matrix4f, _ pCamera: GeometricCamera) {
        let Rcw = Tcw.topLeft3x3()
        let tcw = Tcw.topRight3x1()

        vP2D.removeAll(keepingCapacity: true)
        vP2D.reserveCapacity(vP3Dw.count)

        for i in 0..<vP3Dw.count {
            let P3Dc = lieMatMul(Rcw, vP3Dw[i]) + tcw
            let pt2D = pCamera.project(P3Dc)
            vP2D.append(pt2D)
        }
    }

    /// Sim3Solver::FromCameraToImage
    func FromCameraToImage(_ vP3Dc: [Vector3f], _ vP2D: inout [Vector2f], _ pCamera: GeometricCamera) {
        vP2D.removeAll(keepingCapacity: true)
        vP2D.reserveCapacity(vP3Dc.count)

        for i in 0..<vP3Dc.count {
            let pt2D = pCamera.project(vP3Dc[i])
            vP2D.append(pt2D)
        }
    }
}

/// Sim3Solver::ComputeCentroid: C = P.rowwise().sum() / cols; Pr.col(i) = P.col(i) - C.
func sim3ComputeCentroid(_ P: Matrix3f, _ Pr: inout Matrix3f, _ C: inout Vector3f) {
    // rowwise().sum() of a 3-column matrix (Eigen's unrolled redux tree): c0 + (c1 + c2)
    C = P[0] + (P[1] + P[2])
    C = C / 3
    for i in 0..<3 {
        Pr[i] = P[i] - C
    }
}

/// The numerical core of Sim3Solver::ComputeSim3 (Horn 1987): returns R12, s12, t12, T12, T21.
func sim3ComputeCore(_ P1: Matrix3f, _ P2: Matrix3f, _ mbFixScale: Bool)
    -> (R12: Matrix3f, s12: Float, t12: Vector3f, T12: Matrix4f, T21: Matrix4f) {
    // Custom implementation of:
    // Horn 1987, Closed-form solution of absolute orientataion using unit quaternions

    // Step 1: Centroid and relative coordinates

    var Pr1 = Matrix3f() // Relative coordinates to centroid (set 1)
    var Pr2 = Matrix3f() // Relative coordinates to centroid (set 2)
    var O1 = Vector3f(repeating: 0) // Centroid of P1
    var O2 = Vector3f(repeating: 0) // Centroid of P2

    sim3ComputeCentroid(P1, &Pr1, &O1)
    sim3ComputeCentroid(P2, &Pr2, &O2)

    // Step 2: Compute M matrix

    let M = lieMatMul(Pr2, Pr1.transpose)

    // Step 3: Compute N matrix (the entries are float expressions stored in doubles)
    let N11 = Double((M[r: 0, c: 0] + M[r: 1, c: 1]) + M[r: 2, c: 2])
    let N12 = Double(M[r: 1, c: 2] - M[r: 2, c: 1])
    let N13 = Double(M[r: 2, c: 0] - M[r: 0, c: 2])
    let N14 = Double(M[r: 0, c: 1] - M[r: 1, c: 0])
    let N22 = Double((M[r: 0, c: 0] - M[r: 1, c: 1]) - M[r: 2, c: 2])
    let N23 = Double(M[r: 0, c: 1] + M[r: 1, c: 0])
    let N24 = Double(M[r: 2, c: 0] + M[r: 0, c: 2])
    let N33 = Double((-M[r: 0, c: 0] + M[r: 1, c: 1]) - M[r: 2, c: 2])
    let N34 = Double(M[r: 1, c: 2] + M[r: 2, c: 1])
    let N44 = Double((-M[r: 0, c: 0] - M[r: 1, c: 1]) + M[r: 2, c: 2])

    let Nrows: [Float] = [
        Float(N11), Float(N12), Float(N13), Float(N14),
        Float(N12), Float(N22), Float(N23), Float(N24),
        Float(N13), Float(N23), Float(N33), Float(N34),
        Float(N14), Float(N24), Float(N34), Float(N44)]

    // Step 4: Eigenvector of the highest eigenvalue
    // Eigen::EigenSolver<Eigen::Matrix4f> (bit-exact port below); LAPACK sgeev only for the case the
    // port does not cover (a 2x2 block with complex eigenvalues in the real Schur form, which the
    // symmetric N does not produce in practice).
    var eval: [Float]
    var evec = MatrixXf(4, 4) // evec[0] is the quaternion of the desired rotation
    var Nm = Sim3Mat4()
    for r in 0..<4 { for c in 0..<4 { Nm[r, c] = Nrows[r * 4 + c] } }
    if let es = sim3EigenSolver4f(Nm) {
        eval = es.eval
        for r in 0..<4 { for c in 0..<4 { evec[r, c] = es.evec[r, c] } }
    } else {
        let es = MatrixXf(rows: 4, cols: 4, rowMajor: Nrows).eigenSolver()
        eval = es.eigenvaluesReal
        evec = es.eigenvectorsReal
    }

    // eval.maxCoeff(&maxIndex): the first maximum
    var maxIndex = 0
    for i in 1..<4 where eval[i] > eval[maxIndex] { maxIndex = i }

    var vec = Vector3f(evec[1, maxIndex], evec[2, maxIndex], evec[3, maxIndex]) // sin*axis

    // Rotation angle. sin is the norm of the imaginary part, cos is the real part
    // atan2(float, float) -> atan2f, stored in a double
    let ang = Double(atan2(eigenNorm(vec), evec[0, maxIndex]))

    // 2*ang is a double scalar promoted to float by Eigen
    let scale2ang = Float(2 * ang)
    let vnorm = eigenNorm(vec)
    if vnorm > 0 { // port guard (README.md, "Guards"): upstream divides 0 by 0 for a zero rotation (NaN)
        vec = (scale2ang * vec) / vnorm // Angle-axis representation. quaternion angle is the half
    }
    let R12 = Sophus.SO3f.exp(vec).matrix()

    return sim3FinishCore(Pr1, Pr2, O1, O2, R12, mbFixScale)
}

/// Steps 5 to 8 of Sim3Solver::ComputeSim3, given the rotation R12 and the centred sets.
func sim3FinishCore(_ Pr1: Matrix3f, _ Pr2: Matrix3f, _ O1: Vector3f, _ O2: Vector3f, _ R12: Matrix3f, _ mbFixScale: Bool)
    -> (R12: Matrix3f, s12: Float, t12: Vector3f, T12: Matrix4f, T21: Matrix4f) {
    // Step 5: Rotate set 2
    let P3 = lieMatMul(R12, Pr2)

    // Step 6: Scale

    var s12: Float
    if !mbFixScale {
        // (Pr1.array() * P3.array()).sum() and (P3.array() * P3.array()).sum(): float sums
        let nom = Double(eigenArraySum9(Pr1, P3))
        let den = Double(eigenArraySum9(P3, P3))

        s12 = Float(nom / den)
    } else {
        s12 = 1.0
    }

    // Step 7: Translation
    let t12 = O1 - lieMatMul(s12 * R12, O2)

    // Step 8: Transformation

    // Step 8.1 T12
    let sR = s12 * R12
    let T12 = Matrix4f(R: sR, t: t12)

    // Step 8.2 T21
    // (1.0/ms12i) is a double scalar promoted to float
    let sRinv = Float(1.0 / Double(s12)) * R12.transpose

    let tinv = -lieMatMul(sRinv, t12)
    let T21 = Matrix4f(R: sRinv, t: tinv)

    return (R12, s12, t12, T12, T21)
}

/// (a.array() * b.array()).sum() of two 3x3 float matrices, in the order of the library's compiled
/// Sim3Solver::ComputeSim3 (arm64, clang -O3, read from the disassembly of liborbslam3.a): the products
/// are formed as 2-lane vectors (p0,p1)+(p2,p3) and (p4,p5)+(p6,p7), these two are added, the lanes are
/// added pairwise (faddp) and the 9th product comes last:
/// ((p0+p2)+(p4+p6)) + ((p1+p3)+(p5+p7)) + p8. The products are plain fmul (no fma contraction).
@inline(__always) func eigenArraySum9(_ a: Matrix3f, _ b: Matrix3f) -> Float {
    let p = (0..<9).map { a[$0 / 3][$0 % 3] * b[$0 / 3][$0 % 3] }
    let l0 = (p[0] + p[2]) + (p[4] + p[6])
    let l1 = (p[1] + p[3]) + (p[5] + p[7])
    return (l0 + l1) + p[8]
}

// MARK: - Eigen::EigenSolver<Eigen::Matrix4f> (bit-exact port of the real-eigenvalue path)

/// 4x4 float matrix, column-major: a[c * 4 + r] is (r, c).
private struct Sim3Mat4 {
    var a = [Float](repeating: 0, count: 16)
    subscript(r: Int, c: Int) -> Float {
        get { a[c * 4 + r] }
        set { a[c * 4 + r] = newValue }
    }
}

/// apply_rotation_in_the_plane on (x, y) = (row / column p, row / column q) with rotation (c, s):
/// x' = fma(c, x, s*y), y' = fma(-s, x, c*y) (the contraction of c*x + s*y and -s*x + c*y; see
/// eigenRotScalar in TwoViewReconstruction.swift). Eigen returns early for the identity rotation.
@inline(__always) private func sim3Rot(_ x: inout Float, _ y: inout Float, _ c: Float, _ s: Float) {
    let xi = x, yi = y
    x = (s * yi).addingProduct(c, xi)
    y = (c * yi).addingProduct(-s, xi)
}

/// JacobiRotation<float>::makeGivens(p, q) (real version, Jacobi.h)
private func sim3MakeGivens(_ p: Float, _ q: Float) -> (c: Float, s: Float) {
    if q == 0 {
        return (p < 0 ? -1 : 1, 0)
    } else if p == 0 {
        return (0, q < 0 ? 1 : -1)
    } else if abs(p) > abs(q) {
        let t = q / p
        var u = (1 + t * t).squareRoot()
        if p < 0 { u = -u }
        let c = 1 / u
        return (c, -t * c)
    } else {
        let t = p / q
        var u = (1 + t * t).squareRoot()
        if q < 0 { u = -u }
        let s = -1 / u
        return (-t * s, s)
    }
}

/// makeHouseholder of the vector v (c0 = v[0], tail = v[1...]): (essential, tau, beta). The tail's
/// squaredNorm is a plain left-to-right sum of squares (at most 3 entries, below one packet), beta =
/// -sign(c0) sqrt(c0^2 + |tail|^2) (abs2 is a call: not contracted).
private func sim3MakeHouseholder(_ v: [Float]) -> (ess: [Float], tau: Float, beta: Float) {
    let c0 = v[0]
    var tailSqNorm: Float = 0
    if v.count > 1 {
        tailSqNorm = v[1] * v[1]
        var i = 2
        while i < v.count { tailSqNorm = tailSqNorm + v[i] * v[i]; i += 1 }
    }
    if tailSqNorm <= Float.leastNormalMagnitude {
        return ([Float](repeating: 0, count: v.count - 1), 0, c0)
    }
    var beta = (c0 * c0 + tailSqNorm).squareRoot()
    if c0 >= 0 { beta = -beta }
    let den = c0 - beta
    return ((1..<v.count).map { v[$0] / den }, (beta - c0) / beta, beta)
}

/// applyHouseholderOnTheLeft(essential, tau) on the nr x nc block at (r0, c0) of a 4x4 matrix. The
/// product essential^T * bottom is Eigen's coefficient-based (lazy) product without packets here, each
/// coefficient a left-to-right sum of products (depth 1 or 2); row(0) -= tau * tmp and the outer-product
/// update bottom -= (tau * essential) * tmp are not contracted.
private func sim3HouseholderLeft(_ m: inout Sim3Mat4, _ r0: Int, _ c0: Int, _ nr: Int, _ nc: Int,
                                 _ ess: [Float], _ tau: Float) {
    if nc <= 0 { return }
    if nr == 1 {
        let f = 1 - tau
        for j in 0..<nc { m[r0, c0 + j] = m[r0, c0 + j] * f }
        return
    }
    if tau == 0 { return }
    var tmp = [Float](repeating: 0, count: nc)
    for j in 0..<nc {
        var acc = ess[0] * m[r0 + 1, c0 + j]
        var k = 1
        while k < nr - 1 { acc = acc + ess[k] * m[r0 + 1 + k, c0 + j]; k += 1 }
        tmp[j] = acc
    }
    for j in 0..<nc { tmp[j] = tmp[j] + m[r0, c0 + j] }
    for j in 0..<nc { m[r0, c0 + j] = m[r0, c0 + j] - tau * tmp[j] }
    let te = ess.map { tau * $0 }
    for j in 0..<nc {
        for k in 0..<(nr - 1) { m[r0 + 1 + k, c0 + j] = m[r0 + 1 + k, c0 + j] - tmp[j] * te[k] }
    }
}

/// applyHouseholderOnTheRight(essential, tau) on the nr x nc block at (r0, c0) of a 4x4 matrix.
/// tmp = right * essential is a coefficient-based product; when the block has 4 rows Eigen evaluates it
/// with one Packet4f per column of `right` (res = l0*e0, then fma(l_k, e_k, res)), with fewer rows each
/// coefficient is a left-to-right sum of products. With a dynamic-size essential part (Hessenberg) the
/// packet chain starts from zero (etor_product_packet_impl<ColMajor, Dynamic>: res = 0, then fma), with
/// the fixed-size one (Francis steps) from the product l0*e0. col(0) -= tau * tmp and the outer-product
/// update right -= (tau * tmp) * essential^T are not contracted.
private func sim3HouseholderRight(_ m: inout Sim3Mat4, _ r0: Int, _ c0: Int, _ nr: Int, _ nc: Int,
                                  _ ess: [Float], _ tau: Float, dynamicDepth: Bool) {
    if nc == 1 {
        let f = 1 - tau
        for i in 0..<nr { m[r0 + i, c0] = m[r0 + i, c0] * f }
        return
    }
    if tau == 0 { return }
    var tmp = [Float](repeating: 0, count: nr)
    let packet = nr == 4
    for i in 0..<nr {
        var acc = packet && dynamicDepth ? Float(0).addingProduct(m[r0 + i, c0 + 1], ess[0]) : m[r0 + i, c0 + 1] * ess[0]
        var k = 1
        while k < nc - 1 {
            if packet {
                acc = acc.addingProduct(m[r0 + i, c0 + 1 + k], ess[k])
            } else {
                acc = acc + m[r0 + i, c0 + 1 + k] * ess[k]
            }
            k += 1
        }
        tmp[i] = acc
    }
    for i in 0..<nr { tmp[i] = tmp[i] + m[r0 + i, c0] }
    for i in 0..<nr { m[r0 + i, c0] = m[r0 + i, c0] - tau * tmp[i] }
    let tt = tmp.map { tau * $0 }
    for j in 0..<(nc - 1) {
        for i in 0..<nr { m[r0 + i, c0 + 1 + j] = m[r0 + i, c0 + 1 + j] - ess[j] * tt[i] }
    }
}

/// Eigen::EigenSolver<Eigen::Matrix4f>(N): eigenvalues().real() and eigenvectors().real(), Eigen 3.4.0
/// (EigenSolver.h, RealSchur.h, HessenbergDecomposition.h, Householder) operation by operation:
/// scaling by the largest |entry|, the Householder reduction to Hessenberg form and Q, the Francis
/// double-shift QR iteration (computeShift, initFrancisQRStep, performFrancisQRStep, splitOffTwoRows
/// with Givens rotations, at most 40 * 4 iterations), the back-substitution for the eigenvectors of
/// the quasi-triangular T, the back transformation (a coefficient-based product evaluated with one
/// Packet4f per column: fma chains) and the normalisation of each eigenvector. Returns nil when the
/// real Schur form has a 2x2 block with complex eigenvalues (not ported; the caller then uses LAPACK)
/// or Eigen would report a failure.
private func sim3EigenSolver4f(_ N: Sim3Mat4) -> (eval: [Float], evec: Sim3Mat4)? {
    let n = 4
    let eps = Float.ulpOfOne
    // RealSchur::compute: scale = matrix.cwiseAbs().maxCoeff()
    var scale: Float = abs(N.a[0])
    for i in 1..<16 { let v = abs(N.a[i]); if v > scale { scale = v } }
    if scale < Float.leastNormalMagnitude || !scale.isFinite { return nil }

    // HessenbergDecomposition::_compute on N / scale
    var H = Sim3Mat4()
    for i in 0..<16 { H.a[i] = N.a[i] / scale }
    var hCoeffs = [Float](repeating: 0, count: n - 1)
    for i in 0..<(n - 1) {
        let rem = n - i - 1
        let v = (0..<rem).map { H[i + 1 + $0, i] }
        let (ess, h, beta) = sim3MakeHouseholder(v)
        for k in 0..<(rem - 1) { H[i + 2 + k, i] = ess[k] }   // the essential part is stored in place
        H[i + 1, i] = beta
        hCoeffs[i] = h
        sim3HouseholderLeft(&H, i + 1, i + 1, rem, rem, ess, h)
        sim3HouseholderRight(&H, 0, i + 1, n, rem, ess, h, dynamicDepth: true)
    }
    // m_hess.matrixQ().evalTo(m_matU): HouseholderSequence(length 3, shift 1) applied to I
    var U = Sim3Mat4()
    for i in 0..<n { U[i, i] = 1 }
    var k = n - 2
    while k >= 0 {
        let corner = n - k - 1
        let ess = (0..<(corner - 1)).map { H[k + 2 + $0, k] }
        sim3HouseholderLeft(&U, n - corner, n - corner, corner, corner, ess, hCoeffs[k])
        k -= 1
    }
    // matrixH(): the packed matrix with the part below the subdiagonal set to zero
    var T = H
    T[2, 0] = 0; T[3, 0] = 0; T[3, 1] = 0

    // RealSchur::computeFromHessenberg
    let maxIters = 40 * n
    var iu = n - 1
    var iter = 0
    var totalIter = 0
    var exshift: Float = 0
    // computeNormOfT: sum over j of |T(0..min(n, j+2)-1, j)| (4 entries: one packet, predux)
    var norm: Float = 0
    for j in 0..<n {
        let len = min(n, j + 2)
        var s: Float
        if len == 4 {
            s = (abs(T[0, j]) + abs(T[2, j])) + (abs(T[1, j]) + abs(T[3, j]))
        } else {
            s = abs(T[0, j])
            for r in 1..<len { s = s + abs(T[r, j]) }
        }
        norm += s
    }
    let considerAsZero = max(norm * (eps * eps), Float.leastNormalMagnitude)
    if norm != 0 {
        while iu >= 0 {
            // findSmallSubdiagEntry
            var il = iu
            while il > 0 {
                var s = abs(T[il - 1, il - 1]) + abs(T[il, il])
                s = max(s * eps, considerAsZero)
                if abs(T[il, il - 1]) <= s { break }
                il -= 1
            }
            if il == iu {
                T[iu, iu] = T[iu, iu] + exshift
                if iu > 0 { T[iu, iu - 1] = 0 }
                iu -= 1
                iter = 0
            } else if il == iu - 1 {
                // splitOffTwoRows
                let p = 0.5 * (T[iu - 1, iu - 1] - T[iu, iu])
                let q = (T[iu, iu - 1] * T[iu - 1, iu]).addingProduct(p, p)
                T[iu, iu] = T[iu, iu] + exshift
                T[iu - 1, iu - 1] = T[iu - 1, iu - 1] + exshift
                if q >= 0 {
                    let z = abs(q).squareRoot()
                    let (c, s) = p >= 0 ? sim3MakeGivens(p + z, T[iu, iu - 1]) : sim3MakeGivens(p - z, T[iu, iu - 1])
                    if !(c == 1 && s == 0) {
                        // rightCols(size-iu+1).applyOnTheLeft(iu-1, iu, rot.adjoint()): (c, -s)
                        for j in (iu - 1)..<n {
                            var x = T[iu - 1, j], y = T[iu, j]
                            sim3Rot(&x, &y, c, -s)
                            T[iu - 1, j] = x; T[iu, j] = y
                        }
                        // topRows(iu+1).applyOnTheRight(iu-1, iu, rot): columns with rot.transpose() = (c, -s)
                        for r in 0...iu {
                            var x = T[r, iu - 1], y = T[r, iu]
                            sim3Rot(&x, &y, c, -s)
                            T[r, iu - 1] = x; T[r, iu] = y
                        }
                        for r in 0..<n {
                            var x = U[r, iu - 1], y = U[r, iu]
                            sim3Rot(&x, &y, c, -s)
                            U[r, iu - 1] = x; U[r, iu] = y
                        }
                    }
                    T[iu, iu - 1] = 0
                }
                if iu > 1 { T[iu - 1, iu - 2] = 0 }
                iu -= 2
                iter = 0
            } else {
                // computeShift
                var sh0 = T[iu, iu], sh1 = T[iu - 1, iu - 1], sh2 = T[iu, iu - 1] * T[iu - 1, iu]
                if iter == 10 {
                    exshift += sh0
                    for i in 0...iu { T[i, i] = T[i, i] - sh0 }
                    let s = abs(T[iu, iu - 1]) + abs(T[iu - 1, iu - 2])
                    sh0 = 0.75 * s
                    sh1 = 0.75 * s
                    sh2 = (-0.4375 * s) * s
                }
                if iter == 30 {
                    var s = (sh1 - sh0) / 2.0
                    s = sh2.addingProduct(s, s)
                    if s > 0 {
                        s = s.squareRoot()
                        if sh1 < sh0 { s = -s }
                        s = s + (sh1 - sh0) / 2.0
                        s = sh0 - sh2 / s
                        exshift += s
                        for i in 0...iu { T[i, i] = T[i, i] - s }
                        sh0 = 0.964; sh1 = 0.964; sh2 = 0.964
                    }
                }
                iter += 1
                totalIter += 1
                if totalIter > maxIters { break }
                // initFrancisQRStep
                var v: [Float] = [0, 0, 0]
                var im = iu - 2
                while im >= il {
                    let Tmm = T[im, im]
                    let r = sh0 - Tmm
                    let s = sh1 - Tmm
                    v[0] = (-sh2).addingProduct(r, s) / T[im + 1, im] + T[im, im + 1]
                    v[1] = ((T[im + 1, im + 1] - Tmm) - r) - s
                    v[2] = T[im + 2, im + 1]
                    if im == il { break }
                    let lhs = T[im, im - 1] * (abs(v[1]) + abs(v[2]))
                    let rhs = v[0] * ((abs(T[im - 1, im - 1]) + abs(Tmm)) + abs(T[im + 1, im + 1]))
                    if abs(lhs) < eps * rhs { break }
                    im -= 1
                }
                // performFrancisQRStep
                for kk in im...(iu - 2) {
                    let first = kk == im
                    let vv = first ? v : [T[kk, kk - 1], T[kk + 1, kk - 1], T[kk + 2, kk - 1]]
                    let (ess, tau, beta) = sim3MakeHouseholder(vv)
                    if beta != 0 {
                        if first && kk > il {
                            T[kk, kk - 1] = -T[kk, kk - 1]
                        } else if !first {
                            T[kk, kk - 1] = beta
                        }
                        sim3HouseholderLeft(&T, kk, kk, 3, n - kk, ess, tau)
                        sim3HouseholderRight(&T, 0, kk, min(iu, kk + 3) + 1, 3, ess, tau, dynamicDepth: false)
                        sim3HouseholderRight(&U, 0, kk, n, 3, ess, tau, dynamicDepth: false)
                    }
                }
                let (ess, tau, beta) = sim3MakeHouseholder([T[iu - 1, iu - 2], T[iu, iu - 2]])
                if beta != 0 {
                    T[iu - 1, iu - 2] = beta
                    sim3HouseholderLeft(&T, iu - 1, iu - 1, 2, n - iu + 1, ess, tau)
                    sim3HouseholderRight(&T, 0, iu - 1, iu + 1, 2, ess, tau, dynamicDepth: false)
                    sim3HouseholderRight(&U, 0, iu - 1, n, 2, ess, tau, dynamicDepth: false)
                }
                var i = im + 2
                while i <= iu {
                    T[i, i - 2] = 0
                    if i > im + 2 { T[i, i - 3] = 0 }
                    i += 1
                }
            }
        }
    }
    if totalIter > maxIters { return nil }
    for i in 0..<16 { T.a[i] = T.a[i] * scale }

    // EigenSolver::compute: the eigenvalues (real path only)
    var eval = [Float](repeating: 0, count: n)
    for i in 0..<n {
        if i == n - 1 || T[i + 1, i] == 0 {
            eval[i] = T[i, i]
            if !eval[i].isFinite { return nil }
        } else {
            return nil   // a complex conjugate pair
        }
    }

    // doComputeEigenvectors (real eigenvalues)
    var norm2: Float = 0
    for j in 0..<n {
        let c0 = max(j - 1, 0)
        var s = abs(T[j, c0])
        if c0 + 1 < n { for c in (c0 + 1)..<n { s = s + abs(T[j, c]) } }
        norm2 += s
    }
    if norm2 == 0 { return nil }
    var nn = n - 1
    while nn >= 0 {
        let p = eval[nn]
        var l = nn
        T[nn, nn] = 1
        var i = nn - 1
        while i >= 0 {
            let w = T[i, i] - p
            // m_matT.row(i).segment(l, n-l+1).dot(m_matT.col(n).segment(l, n-l+1)): left-to-right
            var r = T[i, l] * T[l, nn]
            if l + 1 <= nn { for c in (l + 1)...nn { r = r + T[i, c] * T[c, nn] } }
            l = i
            if w != 0 {
                T[i, nn] = -r / w
            } else {
                T[i, nn] = -r / (eps * norm2)
            }
            let t = abs(T[i, nn])
            if (eps * t) * t > 1 {
                for rr in i..<n { T[rr, nn] = T[rr, nn] / t }
            }
            i -= 1
        }
        nn -= 1
    }
    // back transformation: m_tmp = m_eivec.leftCols(j+1) * m_matT.col(j).segment(0, j+1)
    var V = U
    var j = n - 1
    while j >= 0 {
        var tmp = [Float](repeating: 0, count: n)
        for r in 0..<n {
            var acc = Float(0).addingProduct(U[r, 0], T[0, j])
            if j >= 1 { for c in 1...j { acc = acc.addingProduct(U[r, c], T[c, j]) } }
            tmp[r] = acc
        }
        for r in 0..<n { V[r, j] = tmp[r]; U[r, j] = tmp[r] }
        j -= 1
    }
    // eigenvectors(): each column cast to complex and normalised. squaredNorm of the complex column
    // (fixed size 4, unrolled redux: (p0 + p1) + (p2 + p3)), then `col /= sqrt(z)` divides by the complex
    // scalar (sqrt(z), 0): Eigen's NEON pdiv<Packet2cf> computes a * conj(b) / |b|^2, i.e. per real part
    // (x * nrm) / (nrm * nrm) (measured against the compiled Eigen: 16000 of 16000 columns identical,
    // x / nrm agrees in about a third).
    for c in 0..<n {
        let sq = (V[0, c] * V[0, c] + V[1, c] * V[1, c]) + (V[2, c] * V[2, c] + V[3, c] * V[3, c])
        if sq > 0 {
            let nrm = sq.squareRoot()
            let nrm2 = nrm * nrm
            for r in 0..<n { V[r, c] = (V[r, c] * nrm) / nrm2 }
        }
    }
    return (eval, V)
}
