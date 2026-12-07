//
//  MLPnPsolver.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's MLPnPsolver (src/MLPnPsolver.cpp, include/MLPnPsolver.h, commit
//  4452a3c; MLPnP by Steffen Urban, used by Tracking::Relocalization): the constructor,
//  SetRansacParameters, iterate, CheckInliers, Refine, computePose, mlpnp_gn,
//  mlpnp_residuals_and_jacs, mlpnpJacs, rodrigues2rot, rot2rodrigues.
//  Changes: KeyFrame / MapPoint references. Eigen's decompositions are ported operation by operation
//  (Eigen 3.4.0) instead of LAPACK (an exception to PORTING.md section 3: with LAPACK dgesvd / dsyevd
//  computePose differed from the C++ by up to 4e-9): the nullspaces of the bearing vectors
//  (JacobiSVD<MatrixXd, HouseholderQRPreconditioner>(f^T, ComputeFullV).matrixV().block(0, 1, 3, 2))
//  use MatrixXd.jacobiSVDHouseholderQRFullV(row:) (DenseMatrix.swift; the null space is
//  2-dimensional, so another SVD would return another basis), the 12x12 / 9x9 system and the
//  Frobenius projections to SO(3) use eigenJacobiSVD (JacobiSVD<MatrixXd>, TwoViewReconstruction.swift),
//  the planarity test's SelfAdjointEigenSolver<Matrix3d> is mlpSelfAdjointEigenSolver3d (closed-form
//  3x3 tridiagonalisation, implicit symmetric QR, sorted eigenvalues), its FullPivHouseholderQR rank a
//  direct scalar port (3x3), the Gauss-Newton step's LDLT the port in DenseMatrix.swift.
//  Matrix3d::determinant() follows Eigen 3.4.0's expansion along row 0 (only its sign is used).
//  Verified bit for bit against the original C++ (scripts/oss_check/geometry-solvers: 48 scenes on
//  real keypoints, general / planar / 50 % outliers): SetRansacParameters, the bearing vectors, every
//  iterate(5) call (flags, counts, inliers, Tout), computePose on 576 index sets (all points, inliers,
//  random 6-point sets; planar and non-planar), rot2rodrigues and rodrigues2rot.
//  Eigen::SparseMatrix Kll (block diagonal covariances) is held as a dense matrix; it is only built
//  when the covariances are used, which Tracking never does (one covariance is passed for 6 or more
//  correspondences, so use_cov is false), otherwise Kll is an empty matrix.
//  mlpnpJacs is the C++ expression list translated by a script (every statement, in order), with the
//  multiply-adds contracted as clang does (fma(a, b, c) for a*b + c, PORTING.md).
//  Refine, as in the C++, computes a pose with computePose but does not store it (CheckInliers keeps
//  using the pose of the last iterate step).
//  Port guard (hang guard, README.md "Guards"; 4 Dec 2026, PORTING.md section 2): iterate stops at
//  mRansacMaxIts. It acts on every
//  iterate call past mRansacMaxIts: where the C++ can hang (below), and also where the C++ would go on
//  and return a later refined pose (bNoMore false) that Relocalization might accept, so it can change
//  a defined result there. The C++ loop `while(mnIterations<mRansacMaxIts || nCurrentIterations<nIterations)`
//  (Sim3Solver: `&&`) runs nIterations more rounds on every call past the limit, and a round whose
//  model passes Refine returns true with bNoMore false, so the candidate is never discarded.
//  Tracking::Relocalization's `while(nCandidates>0 && !bMatch)` then ends only when nIterations rounds
//  in a row find no model. Measured with the C++ oracle (tracking check mono+, inert mapper):
//  9559250e9a frame 383, one candidate, N = 19, mRansacMaxIts = 30: after 20 s 43,144 rounds (43,114
//  past the limit), 41,178 calls, every one true, nGood 47-48 (< 50), never discarded; advio-15 frame
//  1159 the same (N = 22, nGood 37-43). With the stop the candidate is discarded on the first call after
//  mRansacMaxIts rounds (after one more try of the best model, as the C++ does whenever its loop ends);
//  up to mRansacMaxIts every round is the C++ round, so relocalisations that stay within the limit are
//  unchanged; past it the port gives up on the candidate where the C++ keeps trying (and may succeed).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (SelfAdjointEigenSolver, 3x3 tridiagonalisation, the 3x3 determinant): MPL 2.0,
//  Copyright (C) 2008-2010 Gael Guennebaud, Jitse Niesen, Benoit Jacob and others.
//  MLPnP: Copyright (C) 2016 Steffen Urban, BSD licence (as included in ORB-SLAM3).
//

import Foundation
import simd

final class MLPnPsolver {
    var mvpMapPointMatches: [MapPoint?]
    var mvP2D: [Point2f] = []
    var mvBearingVecs: [Vector3d] = []
    var mvSigma2: [Float] = []
    var mvP3Dw: [Vector3d] = []
    var mvKeyPointIndices: [Int] = []

    // Current Estimation
    var mRi: [[Double]] = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]
    var mti: [Double] = [0, 0, 0]
    var mTcwi = Matrix4f.identity
    var mvbInliersi: [Bool] = []
    var mnInliersi: Int = 0

    // Current Ransac State
    var mnIterations: Int = 0
    var mvbBestInliers: [Bool] = []
    var mnBestInliers: Int = 0
    var mBestTcw = Matrix4f.identity

    // Refined
    var mRefinedTcw = Matrix4f.identity
    var mvbRefinedInliers: [Bool] = []
    var mnRefinedInliers: Int = 0

    var N: Int = 0
    var mvAllIndices: [Int] = []

    // RANSAC parameters
    var mRansacProb: Double = 0.99
    var mRansacMinInliers: Int = 8
    var mRansacMaxIts: Int = 300
    var mRansacEpsilon: Float = 0.4
    var mRansacTh: Float = 5.991
    var mRansacMinSet: Int = 6
    var mvMaxError: [Float] = []
    var mpCamera: GeometricCamera?

    /// MLPnPsolver(const Frame &F, const vector<MapPoint*> &vpMapPointMatches)
    init(_ F: Frame, _ vpMapPointMatches: [MapPoint?]) {
        mnInliersi = 0
        mnIterations = 0
        mnBestInliers = 0
        N = 0
        mpCamera = F.mpCamera
        mvpMapPointMatches = vpMapPointMatches
        mvBearingVecs.reserveCapacity(F.mvpMapPoints.count)
        mvP2D.reserveCapacity(F.mvpMapPoints.count)
        mvSigma2.reserveCapacity(F.mvpMapPoints.count)
        mvP3Dw.reserveCapacity(F.mvpMapPoints.count)
        mvKeyPointIndices.reserveCapacity(F.mvpMapPoints.count)
        mvAllIndices.reserveCapacity(F.mvpMapPoints.count)

        var idx = 0
        for i in 0..<mvpMapPointMatches.count {
            if let pMP = vpMapPointMatches[i] {
                if !pMP.isBad() {
                    if i >= F.mvKeysUn.count { continue }
                    let kp = F.mvKeysUn[i]

                    mvP2D.append(Point2f(kp.x, kp.y))
                    mvSigma2.append(F.mvLevelSigma2[kp.octave])

                    // Bearing vector should be normalized
                    var cv_br = mpCamera!.unproject(Point2f(kp.x, kp.y))
                    cv_br = Point3f(cv_br.x / cv_br.z, cv_br.y / cv_br.z, cv_br.z / cv_br.z)
                    let br = Vector3d(Double(cv_br.x), Double(cv_br.y), Double(cv_br.z))
                    mvBearingVecs.append(br)

                    // 3D coordinates
                    let posEig = pMP.GetWorldPos()
                    let pos = Vector3d(Double(posEig[0]), Double(posEig[1]), Double(posEig[2]))
                    mvP3Dw.append(pos)

                    mvKeyPointIndices.append(i)
                    mvAllIndices.append(idx)

                    idx += 1
                }
            }
        }

        SetRansacParameters()
    }

    // RANSAC methods
    /// MLPnPsolver::iterate
    func iterate(_ nIterations: Int, _ bNoMore: inout Bool, _ vbInliers: inout [Bool], _ nInliers: inout Int,
                 _ Tout: inout Matrix4f) -> Bool {
        Tout = Matrix4f.identity
        bNoMore = false
        vbInliers.removeAll()
        nInliers = 0

        if N < mRansacMinInliers {
            bNoMore = true
            return false
        }

        var vAvailableIndices: [Int] = []

        // Port guard (hang guard, file header): the C++ loops `while(mnIterations<mRansacMaxIts ||
        // nCurrentIterations<nIterations)`, so past mRansacMaxIts every call runs nIterations more rounds
        // and may return a refined pose without bNoMore: Relocalization can retry one candidate forever,
        // or accept such a later pose. The port stops at mRansacMaxIts on every call past it (so it also
        // drops those later poses); below it the first operand alone decides, as in the C++.
        while mnIterations < mRansacMaxIts {
            mnIterations += 1

            vAvailableIndices = mvAllIndices

            // Bearing vectors and 3D points used for this ransac iteration
            var bearingVecs = [Vector3d](repeating: Vector3d(repeating: 0), count: mRansacMinSet)
            var p3DS = [Vector3d](repeating: Vector3d(repeating: 0), count: mRansacMinSet)
            var indexes = [Int](repeating: 0, count: mRansacMinSet)

            // Get min set of points
            for i in 0..<mRansacMinSet {
                let randi = DUtils.Random.RandomInt(0, vAvailableIndices.count - 1)

                let idx = vAvailableIndices[randi]

                bearingVecs[i] = mvBearingVecs[idx]
                p3DS[i] = mvP3Dw[idx]
                indexes[i] = i

                vAvailableIndices[randi] = vAvailableIndices[vAvailableIndices.count - 1]
                vAvailableIndices.removeLast()
            }

            // By the moment, we are using MLPnP without covariance info
            let covs = [Matrix3d](repeating: Matrix3d(), count: 1)

            // Result
            var result = Matrix34d()

            // Compute camera pose
            computePose(bearingVecs, p3DS, covs, indexes, &result)

            // Save result
            mRi[0][0] = result[r: 0, c: 0]
            mRi[0][1] = result[r: 0, c: 1]
            mRi[0][2] = result[r: 0, c: 2]

            mRi[1][0] = result[r: 1, c: 0]
            mRi[1][1] = result[r: 1, c: 1]
            mRi[1][2] = result[r: 1, c: 2]

            mRi[2][0] = result[r: 2, c: 0]
            mRi[2][1] = result[r: 2, c: 1]
            mRi[2][2] = result[r: 2, c: 2]

            mti[0] = result[r: 0, c: 3]; mti[1] = result[r: 1, c: 3]; mti[2] = result[r: 2, c: 3]

            // Check inliers
            CheckInliers()

            if mnInliersi >= mRansacMinInliers {
                // If it is the best solution so far, save it
                if mnInliersi > mnBestInliers {
                    mvbBestInliers = mvbInliersi
                    mnBestInliers = mnInliersi

                    // Rcw / tcw: CV_64F converted to CV_32F, then Converter::toMatrix3f / toVector3f
                    mBestTcw = Matrix4f(R: Converter.toMatrix3f(mRi), t: Converter.toVector3f(mti))
                }

                if Refine() {
                    nInliers = mnRefinedInliers
                    vbInliers = [Bool](repeating: false, count: mvpMapPointMatches.count)
                    for i in 0..<N {
                        if mvbRefinedInliers[i] {
                            vbInliers[mvKeyPointIndices[i]] = true
                        }
                    }
                    Tout = mRefinedTcw
                    return true
                }
            }
        }

        if mnIterations >= mRansacMaxIts {
            bNoMore = true
            if mnBestInliers >= mRansacMinInliers {
                nInliers = mnBestInliers
                vbInliers = [Bool](repeating: false, count: mvpMapPointMatches.count)
                for i in 0..<N {
                    if mvbBestInliers[i] {
                        vbInliers[mvKeyPointIndices[i]] = true
                    }
                }
                Tout = mBestTcw
                return true
            }
        }

        return false
    }

    /// MLPnPsolver::SetRansacParameters
    func SetRansacParameters(_ probability: Double = 0.99, _ minInliers: Int = 8, _ maxIterations: Int = 300,
                             _ minSet: Int = 6, _ epsilon: Float = 0.4, _ th2: Float = 5.991) {
        mRansacProb = probability
        mRansacMinInliers = minInliers
        mRansacMaxIts = maxIterations
        mRansacEpsilon = epsilon
        mRansacMinSet = minSet

        N = mvP2D.count // number of correspondences

        // vector<bool>::resize(N)
        if mvbInliersi.count > N { mvbInliersi.removeLast(mvbInliersi.count - N) }
        while mvbInliersi.count < N { mvbInliersi.append(false) }

        // Adjust Parameters according to number of correspondences
        var nMinInliers = cppInt(Float(N) * mRansacEpsilon)
        if nMinInliers < mRansacMinInliers {
            nMinInliers = mRansacMinInliers
        }
        if nMinInliers < minSet {
            nMinInliers = minSet
        }
        mRansacMinInliers = nMinInliers

        if mRansacEpsilon < Float(mRansacMinInliers) / Float(N) {
            mRansacEpsilon = Float(mRansacMinInliers) / Float(N)
        }

        // Set RANSAC iterations according to probability, epsilon, and max iterations
        var nIterations: Int

        if mRansacMinInliers == N {
            nIterations = 1
        } else {
            // std::pow(float, int) promotes to double
            nIterations = cppInt(ceil(log(1 - mRansacProb) / log(1 - pow(Double(mRansacEpsilon), 3.0))))
        }

        mRansacMaxIts = max(1, min(nIterations, mRansacMaxIts))

        mvMaxError = [Float](repeating: 0, count: mvSigma2.count)
        for i in 0..<mvSigma2.count {
            mvMaxError[i] = mvSigma2[i] * th2
        }
    }

    /// MLPnPsolver::CheckInliers
    func CheckInliers() {
        mnInliersi = 0

        for i in 0..<N {
            let p = mvP3Dw[i]
            // cv::Point3f P3Dw(p(0),p(1),p(2)): the doubles are rounded to float
            let P3Dw = Point3f(Float(p[0]), Float(p[1]), Float(p[2]))
            let P2D = mvP2D[i]

            // double expressions r0*x + r1*y + r2*z + t, contracted: fma(r2, z, fma(r0, x, r1*y)) + t
            let xc = Float(((mRi[0][1] * Double(P3Dw.y)).addingProduct(mRi[0][0], Double(P3Dw.x))
                            .addingProduct(mRi[0][2], Double(P3Dw.z))) + mti[0])
            let yc = Float(((mRi[1][1] * Double(P3Dw.y)).addingProduct(mRi[1][0], Double(P3Dw.x))
                            .addingProduct(mRi[1][2], Double(P3Dw.z))) + mti[1])
            let zc = Float(((mRi[2][1] * Double(P3Dw.y)).addingProduct(mRi[2][0], Double(P3Dw.x))
                            .addingProduct(mRi[2][2], Double(P3Dw.z))) + mti[2])

            let P3Dc = Point3f(xc, yc, zc)
            // GeometricCamera::project(const cv::Point3f&) = project(Vector3f) (same arithmetic)
            let uv = mpCamera!.project(Vector3f(P3Dc.x, P3Dc.y, P3Dc.z))

            let distX = P2D.x - uv.x
            let distY = P2D.y - uv.y

            // distX*distX + distY*distY -> fma(distX, distX, distY*distY)
            let error2 = (distY * distY).addingProduct(distX, distX)

            if error2 < mvMaxError[i] {
                mvbInliersi[i] = true
                mnInliersi += 1
            } else {
                mvbInliersi[i] = false
            }
        }
    }

    /// MLPnPsolver::Refine
    func Refine() -> Bool {
        var vIndices: [Int] = []
        vIndices.reserveCapacity(mvbBestInliers.count)

        for i in 0..<mvbBestInliers.count {
            if mvbBestInliers[i] {
                vIndices.append(i)
            }
        }

        // Bearing vectors and 3D points used for this ransac iteration
        var bearingVecs: [Vector3d] = []
        var p3DS: [Vector3d] = []
        var indexes: [Int] = []

        for i in 0..<vIndices.count {
            let idx = vIndices[i]

            bearingVecs.append(mvBearingVecs[idx])
            p3DS.append(mvP3Dw[idx])
            indexes.append(i)
        }

        // By the moment, we are using MLPnP without covariance info
        let covs = [Matrix3d](repeating: Matrix3d(), count: 1)

        // Result
        var result = Matrix34d()

        // Compute camera pose
        computePose(bearingVecs, p3DS, covs, indexes, &result)

        // (the C++ does not copy `result` into mRi / mti here: CheckInliers uses the values of the last
        // iterate step. computePose's result is dropped, exactly as in the C++.)

        // Check inliers
        CheckInliers()

        mnRefinedInliers = mnInliersi
        mvbRefinedInliers = mvbInliersi

        if mnInliersi > mRansacMinInliers {
            mRefinedTcw = Matrix4f(R: Converter.toMatrix3f(mRi), t: Converter.toVector3f(mti))

            return true
        }
        return false
    }

    // MLPnP methods
    /// MLPnPsolver::computePose
    func computePose(_ f: [Vector3d], _ p: [Vector3d], _ covMats: [Matrix3d], _ indices: [Int], _ result: inout Matrix34d) {
        let numberCorrespondences = indices.count
        // assert(numberCorrespondences > 5) is compiled out (NDEBUG)

        var planar = false
        // compute the nullspace of all vectors
        var nullspaces = [MatrixXd](repeating: MatrixXd(0, 0), count: numberCorrespondences)
        var points3 = MatrixXd(3, numberCorrespondences)
        var points3v = [Vector3d](repeating: Vector3d(repeating: 0), count: numberCorrespondences)
        for i in 0..<numberCorrespondences {
            let f_current = f[indices[i]]
            points3.setSegment(0, p[indices[i]], col: i)
            // nullspace of right vector
            // JacobiSVD<MatrixXd, HouseholderQRPreconditioner>(f_current.transpose(), ComputeFullV).matrixV().block(0,1,3,2)
            let V = MatrixXd.jacobiSVDHouseholderQRFullV(row: [f_current.x, f_current.y, f_current.z])
            nullspaces[i] = V.block(0, 1, 3, 2)
            points3v[i] = p[indices[i]]
        }

        //////////////////////////////////////
        // 1. test if we have a planar scene
        //////////////////////////////////////

        let planarTest = (points3 * points3.transpose()).toMatrix3d()
        var eigenRot = Matrix3d.identity

        // if yes -> transform points to new eigen frame
        if mlpFullPivHouseholderQRRank(planarTest) == 2 {
            planar = true
            // self adjoint is faster and more accurate than general eigen solvers
            // also has closed form solution for 3x3 self-adjoint matrices
            // in addition this solver sorts the eigenvalues in increasing order
            let eigen_solver = mlpSelfAdjointEigenSolver3d(planarTest)
            eigenRot = eigen_solver.eigenvectors
            eigenRot = eigenRot.transpose
            for i in 0..<numberCorrespondences {
                points3.setSegment(0, lieMatMul(eigenRot, points3.segment3(0, i)), col: i)
            }
        }
        //////////////////////////////////////
        // 2. stochastic model
        //////////////////////////////////////
        // P = identity (2n x 2n); only materialised when the covariances are used
        var P = MatrixXd(0, 0)
        var use_cov = false

        // if we do have covariance information
        // -> fill covariance matrix
        if covMats.count == numberCorrespondences {
            use_cov = true
            P = MatrixXd.identity(2 * numberCorrespondences)
            var l = 0
            for i in 0..<numberCorrespondences {
                // invert matrix
                let temp0 = nullspaces[i].transpose() * MatrixXd(covMats[i]) * nullspaces[i]
                let temp = temp0.inverse()
                P[l, l] = temp[0, 0]
                P[l, l + 1] = temp[0, 1]
                P[l + 1, l] = temp[1, 0]
                P[l + 1, l + 1] = temp[1, 1]
                l += 2
            }
        }

        //////////////////////////////////////
        // 3. fill the design matrix A
        //////////////////////////////////////
        let rowsA = 2 * numberCorrespondences
        var colsA = 12
        var A: MatrixXd
        if planar {
            colsA = 9
            A = MatrixXd(rowsA, 9)
        } else {
            A = MatrixXd(rowsA, 12)
        }
        A.setZero()

        // fill design matrix
        if planar {
            for i in 0..<numberCorrespondences {
                let pt3_current = points3.segment3(0, i)
                let ns = nullspaces[i]

                // r12
                A[2 * i, 0] = ns[0, 0] * pt3_current[1]
                A[2 * i + 1, 0] = ns[0, 1] * pt3_current[1]
                // r13
                A[2 * i, 1] = ns[0, 0] * pt3_current[2]
                A[2 * i + 1, 1] = ns[0, 1] * pt3_current[2]
                // r22
                A[2 * i, 2] = ns[1, 0] * pt3_current[1]
                A[2 * i + 1, 2] = ns[1, 1] * pt3_current[1]
                // r23
                A[2 * i, 3] = ns[1, 0] * pt3_current[2]
                A[2 * i + 1, 3] = ns[1, 1] * pt3_current[2]
                // r32
                A[2 * i, 4] = ns[2, 0] * pt3_current[1]
                A[2 * i + 1, 4] = ns[2, 1] * pt3_current[1]
                // r33
                A[2 * i, 5] = ns[2, 0] * pt3_current[2]
                A[2 * i + 1, 5] = ns[2, 1] * pt3_current[2]
                // t1
                A[2 * i, 6] = ns[0, 0]
                A[2 * i + 1, 6] = ns[0, 1]
                // t2
                A[2 * i, 7] = ns[1, 0]
                A[2 * i + 1, 7] = ns[1, 1]
                // t3
                A[2 * i, 8] = ns[2, 0]
                A[2 * i + 1, 8] = ns[2, 1]
            }
        } else {
            for i in 0..<numberCorrespondences {
                let pt3_current = points3.segment3(0, i)
                let ns = nullspaces[i]

                // r11
                A[2 * i, 0] = ns[0, 0] * pt3_current[0]
                A[2 * i + 1, 0] = ns[0, 1] * pt3_current[0]
                // r12
                A[2 * i, 1] = ns[0, 0] * pt3_current[1]
                A[2 * i + 1, 1] = ns[0, 1] * pt3_current[1]
                // r13
                A[2 * i, 2] = ns[0, 0] * pt3_current[2]
                A[2 * i + 1, 2] = ns[0, 1] * pt3_current[2]
                // r21
                A[2 * i, 3] = ns[1, 0] * pt3_current[0]
                A[2 * i + 1, 3] = ns[1, 1] * pt3_current[0]
                // r22
                A[2 * i, 4] = ns[1, 0] * pt3_current[1]
                A[2 * i + 1, 4] = ns[1, 1] * pt3_current[1]
                // r23
                A[2 * i, 5] = ns[1, 0] * pt3_current[2]
                A[2 * i + 1, 5] = ns[1, 1] * pt3_current[2]
                // r31
                A[2 * i, 6] = ns[2, 0] * pt3_current[0]
                A[2 * i + 1, 6] = ns[2, 1] * pt3_current[0]
                // r32
                A[2 * i, 7] = ns[2, 0] * pt3_current[1]
                A[2 * i + 1, 7] = ns[2, 1] * pt3_current[1]
                // r33
                A[2 * i, 8] = ns[2, 0] * pt3_current[2]
                A[2 * i + 1, 8] = ns[2, 1] * pt3_current[2]
                // t1
                A[2 * i, 9] = ns[0, 0]
                A[2 * i + 1, 9] = ns[0, 1]
                // t2
                A[2 * i, 10] = ns[1, 0]
                A[2 * i + 1, 10] = ns[1, 1]
                // t3
                A[2 * i, 11] = ns[2, 0]
                A[2 * i + 1, 11] = ns[2, 1]
            }
        }

        //////////////////////////////////////
        // 4. solve least squares
        //////////////////////////////////////
        let AtPA: MatrixXd
        if use_cov {
            AtPA = A.transpose() * P * A // setting up the full normal equations seems to be unstable
        } else {
            AtPA = A.transpose() * A
        }

        // JacobiSVD<MatrixXd> svd_A(AtPA, ComputeFullV)
        let svd_A = eigenJacobiSVD(AtPA.data, AtPA.rows, AtPA.cols, computeU: false)
        var result1 = MatrixXd(colsA, 1)
        for r in 0..<colsA { result1[r, 0] = svd_A.v(r, colsA - 1) }

        ////////////////////////////////
        // now we treat the results differently,
        // depending on the scene (planar or not)
        ////////////////////////////////
        var Rout = Matrix3d()
        var tout = Vector3d(repeating: 0)
        if planar { // planar case
            var tmp = Matrix3d()
            // until now, we only estimated
            // row one and two of the transposed rotation matrix
            tmp[r: 0, c: 0] = 0.0; tmp[r: 0, c: 1] = result1[0, 0]; tmp[r: 0, c: 2] = result1[1, 0]
            tmp[r: 1, c: 0] = 0.0; tmp[r: 1, c: 1] = result1[2, 0]; tmp[r: 1, c: 2] = result1[3, 0]
            tmp[r: 2, c: 0] = 0.0; tmp[r: 2, c: 1] = result1[4, 0]; tmp[r: 2, c: 2] = result1[5, 0]
            // row 3
            tmp[0] = eigenCross(tmp[1], tmp[2])
            tmp = tmp.transpose

            let scale = 1.0 / sqrt(abs(eigenNorm(tmp[1]) * eigenNorm(tmp[2])))
            // find best rotation matrix in frobenius sense
            let svd_R_frob = mlpJacobiSVD3d(tmp)
            var Rout1 = (svd_R_frob.U * svd_R_frob.V.transpose()).toMatrix3d()
            // test if we found a good rotation matrix
            if mlpDeterminant(Rout1) < 0 {
                Rout1 = Rout1 * -1.0
            }
            // rotate this matrix back using the eigen frame
            Rout1 = mlpMul3TN(eigenRot, Rout1)

            let t = scale * Vector3d(result1[6, 0], result1[7, 0], result1[8, 0])
            Rout1 = Rout1.transpose
            Rout1 = Rout1 * -1.0
            if mlpDeterminant(Rout1) < 0.0 {
                Rout1[2] = Rout1[2] * -1.0
            }
            // now we have to find the best out of 4 combinations
            var R1 = Matrix3d(), R2 = Matrix3d()
            R1[0] = Rout1[0]
            R1[1] = Rout1[1]
            R1[2] = Rout1[2]
            R2[0] = -Rout1[0]
            R2[1] = -Rout1[1]
            R2[2] = Rout1[2]

            // Ts[i] = [R | t] (3x4)
            let Rs = [R1, R1, R2, R2]
            let ts = [t, -t, t, -t]

            var normVal = [Double](repeating: 0, count: 4)
            for i in 0..<4 {
                var reproPt: Vector3d
                var norms = 0.0
                for p in 0..<6 {
                    reproPt = lieMatMul(Rs[i], points3v[p]) + ts[i]
                    reproPt = reproPt / eigenNorm(reproPt)
                    norms += (1.0 - eigenDot(reproPt, f[indices[p]]))
                }
                normVal[i] = norms
            }
            // std::min_element: the first smallest
            var idx = 0
            for i in 1..<4 where normVal[i] < normVal[idx] { idx = i }
            Rout = Rs[idx]
            tout = ts[idx]
        } else { // non-planar
            var tmp = Matrix3d()
            tmp[r: 0, c: 0] = result1[0, 0]; tmp[r: 0, c: 1] = result1[3, 0]; tmp[r: 0, c: 2] = result1[6, 0]
            tmp[r: 1, c: 0] = result1[1, 0]; tmp[r: 1, c: 1] = result1[4, 0]; tmp[r: 1, c: 2] = result1[7, 0]
            tmp[r: 2, c: 0] = result1[2, 0]; tmp[r: 2, c: 1] = result1[5, 0]; tmp[r: 2, c: 2] = result1[8, 0]
            // get the scale
            let scale = 1.0 /
                pow(abs(eigenNorm(tmp[0]) * eigenNorm(tmp[1]) * eigenNorm(tmp[2])), 1.0 / 3.0)
            // find best rotation matrix in frobenius sense
            let svd_R_frob = mlpJacobiSVD3d(tmp)
            Rout = (svd_R_frob.U * svd_R_frob.V.transpose()).toMatrix3d()
            // test if we found a good rotation matrix
            if mlpDeterminant(Rout) < 0 {
                Rout = Rout * -1.0
            }
            // scale translation
            tout = lieMatMul(Rout, scale * Vector3d(result1[9, 0], result1[10, 0], result1[11, 0]))

            // find correct direction in terms of reprojection error, just take the first 6 correspondences
            var error = [Double](repeating: 0, count: 2)
            var Ts = [Matrix4d](repeating: Matrix4d.identity, count: 2)
            for s in 0..<2 {
                error[s] = 0.0
                Ts[s] = Matrix4d.identity
                let tt = s == 0 ? tout : -tout
                Ts[s] = Matrix4d(R: Rout, t: tt)
                Ts[s] = eigenInverse(Ts[s])
                let Rs = Ts[s].topLeft3x3(), ts = Ts[s].topRight3x1()
                for p in 0..<6 {
                    var v = lieMatMul(Rs, points3v[p]) + ts
                    v = v / eigenNorm(v)
                    error[s] += (1.0 - eigenDot(v, f[indices[p]]))
                }
            }
            if error[0] < error[1] {
                tout = Ts[0].topRight3x1()
            } else {
                tout = Ts[1].topRight3x1()
            }
            Rout = Ts[0].topLeft3x3()
        }

        //////////////////////////////////////
        // 5. gauss newton
        //////////////////////////////////////
        let omega = rot2rodrigues(Rout)
        var minx = VectorXd(6, 1)
        minx[0] = omega[0]
        minx[1] = omega[1]
        minx[2] = omega[2]
        minx[3] = tout[0]
        minx[4] = tout[1]
        minx[5] = tout[2]

        mlpnp_gn(&minx, points3v, nullspaces, P, use_cov)

        Rout = rodrigues2rot(Vector3d(minx[0], minx[1], minx[2]))
        tout = Vector3d(minx[3], minx[4], minx[5])
        // result inverse as opengv uses this convention
        for r in 0..<3 {
            for c in 0..<3 { result[r: r, c: c] = Rout[r: r, c: c] }
            result[r: r, c: 3] = tout[r]
        }
    }

    /// MLPnPsolver::rodrigues2rot
    func rodrigues2rot(_ omega: Vector3d) -> Matrix3d {
        var R = Matrix3d.identity

        var skewW = Matrix3d()
        skewW[r: 0, c: 0] = 0.0; skewW[r: 0, c: 1] = -omega[2]; skewW[r: 0, c: 2] = omega[1]
        skewW[r: 1, c: 0] = omega[2]; skewW[r: 1, c: 1] = 0.0; skewW[r: 1, c: 2] = -omega[0]
        skewW[r: 2, c: 0] = -omega[1]; skewW[r: 2, c: 1] = omega[0]; skewW[r: 2, c: 2] = 0.0

        let omega_norm = eigenNorm(omega)

        if omega_norm > Double.ulpOfOne {
            // R + sin(n)/n * skewW + (1 - cos(n))/(n*n) * (skewW * skewW): Eigen folds the scalar into the
            // left factor of the product, (c2 * skewW) * skewW (measured bit for bit against Eigen 3.4.0)
            let c1 = sin(omega_norm) / omega_norm
            let c2 = (1 - cos(omega_norm)) / (omega_norm * omega_norm)
            let W2 = lieMatMul(c2 * skewW, skewW)
            for c in 0..<3 {
                for r in 0..<3 {
                    R[r: r, c: c] = (R[r: r, c: c] + c1 * skewW[r: r, c: c]) + W2[r: r, c: c]
                }
            }
        }

        return R
    }

    /// MLPnPsolver::rot2rodrigues
    func rot2rodrigues(_ R: Matrix3d) -> Vector3d {
        var omega = Vector3d(0.0, 0.0, 0.0)

        // R.trace(): the diagonal sum d0 + (d1 + d2)
        let trace = (R[r: 0, c: 0] + (R[r: 1, c: 1] + R[r: 2, c: 2])) - 1.0
        let wnorm = acos(trace / 2.0)
        if wnorm > Double.ulpOfOne {
            omega[0] = (R[r: 2, c: 1] - R[r: 1, c: 2])
            omega[1] = (R[r: 0, c: 2] - R[r: 2, c: 0])
            omega[2] = (R[r: 1, c: 0] - R[r: 0, c: 1])
            let sc = wnorm / (2.0 * sin(wnorm))
            omega = omega * sc
        }
        return omega
    }

    /// MLPnPsolver::mlpnp_gn (Kll is the dense covariance matrix P, empty unless use_cov)
    func mlpnp_gn(_ x: inout VectorXd, _ pts: [Vector3d], _ nullspaces: [MatrixXd], _ Kll: MatrixXd, _ use_cov: Bool) {
        let numObservations = pts.count
        let numUnknowns = 6
        // check redundancy
        // assert((2 * numObservations - numUnknowns) > 0) is compiled out (NDEBUG)
        // =============
        // set all matrices up
        // =============

        var r = VectorXd(2 * numObservations, 1)
        var Jac = MatrixXd(2 * numObservations, numUnknowns)
        var g = VectorXd(numUnknowns, 1)
        var dx = VectorXd(numUnknowns, 1) // result vector

        Jac.setZero()
        r.setZero()
        dx.setZero()
        g.setZero()

        var it_cnt = 0
        var stop = false
        let maxIt = 5
        let epsP = 1e-5

        var JacTSKll: MatrixXd
        var A: MatrixXd
        // solve simple gradient descent
        while it_cnt < maxIt && !stop {
            mlpnp_residuals_and_jacs(x, pts,
                                     nullspaces,
                                     &r, &Jac, true)

            if use_cov {
                JacTSKll = Jac.transpose() * Kll
            } else {
                JacTSKll = Jac.transpose()
            }

            A = JacTSKll * Jac

            // get system matrix
            g = JacTSKll * r

            // solve
            let chol = A.ldlt()
            dx = chol.solve(g)
            // this is to prevent the solution from falling into a wrong minimum
            // if the linear estimate is spurious
            if mlpMaxAbs(dx) > 5.0 || mlpMinAbs(dx) > 1.0 {
                break
            }
            // observation update
            let dl = Jac * dx
            if mlpMaxAbs(dl) < epsP {
                stop = true
                x = x - dx
                break
            } else {
                x = x - dx
            }

            it_cnt += 1
        } // while
        // result
    }

    /// MLPnPsolver::mlpnp_residuals_and_jacs
    func mlpnp_residuals_and_jacs(_ x: VectorXd, _ pts: [Vector3d], _ nullspaces: [MatrixXd], _ r: inout VectorXd,
                                  _ fjac: inout MatrixXd, _ getJacs: Bool) {
        let w = Vector3d(x[0], x[1], x[2])
        let T = Vector3d(x[3], x[4], x[5])

        let R = rodrigues2rot(w)
        var ii = 0

        var jacs = MatrixXd(2, 6)

        for i in 0..<pts.count {
            var ptCam = lieMatMul(R, pts[i]) + T
            ptCam = ptCam / eigenNorm(ptCam)

            let ns = nullspaces[i]
            r[ii] = mlpNullspaceDot(ns, 0, ptCam)
            r[ii + 1] = mlpNullspaceDot(ns, 1, ptCam)
            if getJacs {
                // jacs
                mlpnpJacs(pts[i],
                          ns.segment3(0, 0), ns.segment3(0, 1),
                          w, T,
                          &jacs)

                // r
                fjac[ii, 0] = jacs[0, 0]
                fjac[ii, 1] = jacs[0, 1]
                fjac[ii, 2] = jacs[0, 2]

                fjac[ii, 3] = jacs[0, 3]
                fjac[ii, 4] = jacs[0, 4]
                fjac[ii, 5] = jacs[0, 5]
                // s
                fjac[ii + 1, 0] = jacs[1, 0]
                fjac[ii + 1, 1] = jacs[1, 1]
                fjac[ii + 1, 2] = jacs[1, 2]

                fjac[ii + 1, 3] = jacs[1, 3]
                fjac[ii + 1, 4] = jacs[1, 4]
                fjac[ii + 1, 5] = jacs[1, 5]
            }
            ii += 2
        }
    }

    /// MLPnPsolver::mlpnpJacs: the C++ expression list, translated statement by statement by a script
    /// (clang's multiply-add contraction applied: fma(a, b, c) for a*b + c).
    func mlpnpJacs(_ pt: Vector3d, _ nullspace_r: Vector3d, _ nullspace_s: Vector3d, _ w: Vector3d, _ t: Vector3d,
                   _ jacs: inout MatrixXd) {
        let r1 = nullspace_r[0]
        let r2 = nullspace_r[1]
        let r3 = nullspace_r[2]

        let s1 = nullspace_s[0]
        let s2 = nullspace_s[1]
        let s3 = nullspace_s[2]

        let X1 = pt[0]
        let Y1 = pt[1]
        let Z1 = pt[2]

        let w1 = w[0]
        let w2 = w[1]
        let w3 = w[2]

        let t1 = t[0]
        let t2 = t[1]
        let t3 = t[2]

        let t5: Double = (w1 * w1)
        let t6: Double = (w2 * w2)
        let t7: Double = (w3 * w3)
        let t8: Double = ((t5 + t6) + t7)
        let t9: Double = sqrt(t8)
        let t10: Double = sin(t9)
        let t11: Double = (1.0 / sqrt(t8))
        let t12: Double = cos(t9)
        let t13: Double = (t12 - 1.0)
        let t14: Double = (1.0 / t8)
        let t16: Double = ((t10 * t11) * w3)
        let t17: Double = (((t13 * t14) * w1) * w2)
        let t19: Double = ((t10 * t11) * w2)
        let t20: Double = (((t13 * t14) * w1) * w3)
        let t24: Double = (t6 + t7)
        let t27: Double = (t16 + t17)
        let t28: Double = (Y1 * t27)
        let t29: Double = (t19 - t20)
        let t30: Double = (Z1 * t29)
        let t31: Double = ((t13 * t14) * t24)
        let t32: Double = (t31 + 1.0)
        let t33: Double = (X1 * t32)
        let t15: Double = (((t1 - t28) + t30) + t33)
        let t21: Double = ((t10 * t11) * w1)
        let t22: Double = (((t13 * t14) * w2) * w3)
        let t45: Double = (t5 + t7)
        let t53: Double = (t16 - t17)
        let t54: Double = (X1 * t53)
        let t55: Double = (t21 + t22)
        let t56: Double = (Z1 * t55)
        let t57: Double = ((t13 * t14) * t45)
        let t58: Double = (t57 + 1.0)
        let t59: Double = (Y1 * t58)
        let t18: Double = (((t2 + t54) - t56) + t59)
        let t34: Double = (t5 + t6)
        let t38: Double = (t19 + t20)
        let t39: Double = (X1 * t38)
        let t40: Double = (t21 - t22)
        let t41: Double = (Y1 * t40)
        let t42: Double = ((t13 * t14) * t34)
        let t43: Double = (t42 + 1.0)
        let t44: Double = (Z1 * t43)
        let t23: Double = (((t3 - t39) + t41) + t44)
        let t25: Double = (1.0 / pow(t8, (3.0 / 2.0)))
        let t26: Double = (1.0 / (t8 * t8))
        let t35: Double = (((t12 * t14) * w1) * w2)
        let t36: Double = (((t5 * t10) * t25) * w3)
        let t37: Double = ((((t5 * t13) * t26) * w3) * 2.0)
        let t46: Double = (((t10 * t25) * w1) * w3)
        let t47: Double = (((t5 * t10) * t25) * w2)
        let t48: Double = ((((t5 * t13) * t26) * w2) * 2.0)
        let t49: Double = (t10 * t11)
        let t50: Double = ((t5 * t12) * t14)
        let t51: Double = (((((t13 * t26) * w1) * w2) * w3) * 2.0)
        let t52: Double = ((((t10 * t25) * w1) * w2) * w3)
        let t60: Double = (t15 * t15)
        let t61: Double = (t18 * t18)
        let t62: Double = (t23 * t23)
        let t63: Double = ((t60 + t61) + t62)
        let t64: Double = ((t5 * t10) * t25)
        let t65: Double = (1.0 / sqrt(t63))
        let t66: Double = ((Y1 * r2) * t6)
        let t67: Double = ((Z1 * r3) * t7)
        let t68: Double = ((r1 * t1) * t5)
        let t69: Double = ((r1 * t1) * t6)
        let t70: Double = ((r1 * t1) * t7)
        let t71: Double = ((r2 * t2) * t5)
        let t72: Double = ((r2 * t2) * t6)
        let t73: Double = ((r2 * t2) * t7)
        let t74: Double = ((r3 * t3) * t5)
        let t75: Double = ((r3 * t3) * t6)
        let t76: Double = ((r3 * t3) * t7)
        let t77: Double = ((X1 * r1) * t5)
        let t78: Double = (((X1 * r2) * w1) * w2)
        let t79: Double = (((X1 * r3) * w1) * w3)
        let t80: Double = (((Y1 * r1) * w1) * w2)
        let t81: Double = (((Y1 * r3) * w2) * w3)
        let t82: Double = (((Z1 * r1) * w1) * w3)
        let t83: Double = (((Z1 * r2) * w2) * w3)
        let t84: Double = (((X1 * r1) * t6) * t12)
        let t85: Double = (((X1 * r1) * t7) * t12)
        let t86: Double = (((Y1 * r2) * t5) * t12)
        let t87: Double = (((Y1 * r2) * t7) * t12)
        let t88: Double = (((Z1 * r3) * t5) * t12)
        let t89: Double = (((Z1 * r3) * t6) * t12)
        let t90: Double = ((((X1 * r2) * t9) * t10) * w3)
        let t91: Double = ((((Y1 * r3) * t9) * t10) * w1)
        let t92: Double = ((((Z1 * r1) * t9) * t10) * w2)
        let t102: Double = ((((X1 * r3) * t9) * t10) * w2)
        let t103: Double = ((((Y1 * r1) * t9) * t10) * w3)
        let t104: Double = ((((Z1 * r2) * t9) * t10) * w1)
        let t105: Double = ((((X1 * r2) * t12) * w1) * w2)
        let t106: Double = ((((X1 * r3) * t12) * w1) * w3)
        let t107: Double = ((((Y1 * r1) * t12) * w1) * w2)
        let t108: Double = ((((Y1 * r3) * t12) * w2) * w3)
        let t109: Double = ((((Z1 * r1) * t12) * w1) * w3)
        let t110: Double = ((((Z1 * r2) * t12) * w2) * w3)
        let t93: Double = (((((((((((((((((((((((((((((((((((t66 + t67) + t68) + t69) + t70) + t71) + t72) + t73) + t74) + t75) + t76) + t77) + t78) + t79) + t80) + t81) + t82) + t83) + t84) + t85) + t86) + t87) + t88) + t89) + t90) + t91) + t92) - t102) - t103) - t104) - t105) - t106) - t107) - t108) - t109) - t110)
        let t94: Double = (((t10 * t25) * w1) * w2)
        let t95: Double = (((t6 * t10) * t25) * w3)
        let t96: Double = ((((t6 * t13) * t26) * w3) * 2.0)
        let t97: Double = (((t12 * t14) * w2) * w3)
        let t98: Double = (((t6 * t10) * t25) * w1)
        let t99: Double = ((((t6 * t13) * t26) * w1) * 2.0)
        let t100: Double = ((t6 * t10) * t25)
        let t101: Double = (1.0 / pow(t63, (3.0 / 2.0)))
        let t111: Double = ((t6 * t12) * t14)
        let t112: Double = (((t10 * t25) * w2) * w3)
        let t113: Double = (((t12 * t14) * w1) * w3)
        let t114: Double = (((t7 * t10) * t25) * w2)
        let t115: Double = ((((t7 * t13) * t26) * w2) * 2.0)
        let t116: Double = (((t7 * t10) * t25) * w1)
        let t117: Double = ((((t7 * t13) * t26) * w1) * 2.0)
        let t118: Double = ((t7 * t12) * t14)
        let t119: Double = ((((t13 * t24) * t26) * w1) * 2.0)
        let t120: Double = (((t10 * t24) * t25) * w1)
        let t121: Double = (t119 + t120)
        let t122: Double = ((((t13 * t26) * t34) * w1) * 2.0)
        let t123: Double = (((t10 * t25) * t34) * w1)
        let t131: Double = (((t13 * t14) * w1) * 2.0)
        let t124: Double = ((t122 + t123) - t131)
        let t139: Double = ((t13 * t14) * w3)
        let t125: Double = (((((-t35) + t36) + t37) + t94) - t139)
        let t126: Double = (X1 * t125)
        let t127: Double = ((((t49 + t50) + t51) + t52) - t64)
        let t128: Double = (Y1 * t127)
        let t129: Double = ((t126 + t128).addingProduct((-Z1), t124))
        let t130: Double = ((t23 * t129) * 2.0)
        let t132: Double = ((((t13 * t26) * t45) * w1) * 2.0)
        let t133: Double = (((t10 * t25) * t45) * w1)
        let t138: Double = ((t13 * t14) * w2)
        let t134: Double = (((((-t46) + t47) + t48) + t113) - t138)
        let t135: Double = (X1 * t134)
        let t136: Double = (((((-t49) - t50) + t51) + t52) + t64)
        let t137: Double = (Z1 * t136)
        let t140: Double = ((X1 * s1) * t5)
        let t141: Double = ((Y1 * s2) * t6)
        let t142: Double = ((Z1 * s3) * t7)
        let t143: Double = ((s1 * t1) * t5)
        let t144: Double = ((s1 * t1) * t6)
        let t145: Double = ((s1 * t1) * t7)
        let t146: Double = ((s2 * t2) * t5)
        let t147: Double = ((s2 * t2) * t6)
        let t148: Double = ((s2 * t2) * t7)
        let t149: Double = ((s3 * t3) * t5)
        let t150: Double = ((s3 * t3) * t6)
        let t151: Double = ((s3 * t3) * t7)
        let t152: Double = (((X1 * s2) * w1) * w2)
        let t153: Double = (((X1 * s3) * w1) * w3)
        let t154: Double = (((Y1 * s1) * w1) * w2)
        let t155: Double = (((Y1 * s3) * w2) * w3)
        let t156: Double = (((Z1 * s1) * w1) * w3)
        let t157: Double = (((Z1 * s2) * w2) * w3)
        let t158: Double = (((X1 * s1) * t6) * t12)
        let t159: Double = (((X1 * s1) * t7) * t12)
        let t160: Double = (((Y1 * s2) * t5) * t12)
        let t161: Double = (((Y1 * s2) * t7) * t12)
        let t162: Double = (((Z1 * s3) * t5) * t12)
        let t163: Double = (((Z1 * s3) * t6) * t12)
        let t164: Double = ((((X1 * s2) * t9) * t10) * w3)
        let t165: Double = ((((Y1 * s3) * t9) * t10) * w1)
        let t166: Double = ((((Z1 * s1) * t9) * t10) * w2)
        let t183: Double = ((((X1 * s3) * t9) * t10) * w2)
        let t184: Double = ((((Y1 * s1) * t9) * t10) * w3)
        let t185: Double = ((((Z1 * s2) * t9) * t10) * w1)
        let t186: Double = ((((X1 * s2) * t12) * w1) * w2)
        let t187: Double = ((((X1 * s3) * t12) * w1) * w3)
        let t188: Double = ((((Y1 * s1) * t12) * w1) * w2)
        let t189: Double = ((((Y1 * s3) * t12) * w2) * w3)
        let t190: Double = ((((Z1 * s1) * t12) * w1) * w3)
        let t191: Double = ((((Z1 * s2) * t12) * w2) * w3)
        let t167: Double = (((((((((((((((((((((((((((((((((((t140 + t141) + t142) + t143) + t144) + t145) + t146) + t147) + t148) + t149) + t150) + t151) + t152) + t153) + t154) + t155) + t156) + t157) + t158) + t159) + t160) + t161) + t162) + t163) + t164) + t165) + t166) - t183) - t184) - t185) - t186) - t187) - t188) - t189) - t190) - t191)
        let t168: Double = ((((t13 * t26) * t45) * w2) * 2.0)
        let t169: Double = (((t10 * t25) * t45) * w2)
        let t170: Double = (t168 + t169)
        let t171: Double = ((((t13 * t26) * t34) * w2) * 2.0)
        let t172: Double = (((t10 * t25) * t34) * w2)
        let t176: Double = (((t13 * t14) * w2) * 2.0)
        let t173: Double = ((t171 + t172) - t176)
        let t174: Double = (((((-t49) + t51) + t52) + t100) - t111)
        let t175: Double = (X1 * t174)
        let t177: Double = ((((t13 * t24) * t26) * w2) * 2.0)
        let t178: Double = (((t10 * t24) * t25) * w2)
        let t192: Double = ((t13 * t14) * w1)
        let t179: Double = (((((-t97) + t98) + t99) + t112) - t192)
        let t180: Double = (Y1 * t179)
        let t181: Double = ((((t49 + t51) + t52) - t100) + t111)
        let t182: Double = (Z1 * t181)
        let t193: Double = ((((t13 * t26) * t34) * w3) * 2.0)
        let t194: Double = (((t10 * t25) * t34) * w3)
        let t195: Double = (t193 + t194)
        let t196: Double = ((((t13 * t26) * t45) * w3) * 2.0)
        let t197: Double = (((t10 * t25) * t45) * w3)
        let t200: Double = (((t13 * t14) * w3) * 2.0)
        let t198: Double = ((t196 + t197) - t200)
        let t199: Double = ((t7 * t10) * t25)
        let t201: Double = ((((t13 * t24) * t26) * w3) * 2.0)
        let t202: Double = (((t10 * t24) * t25) * w3)
        let t203: Double = (((((-t49) + t51) + t52) - t118) + t199)
        let t204: Double = (Y1 * t203)
        let t205: Double = (t1 * 2.0)
        let t206: Double = ((Z1 * t29) * 2.0)
        let t207: Double = ((X1 * t32) * 2.0)
        let t208: Double = (((t205 + t206) + t207).addingProduct((-(Y1 * t27)), 2.0))
        let t209: Double = (t2 * 2.0)
        let t210: Double = ((X1 * t53) * 2.0)
        let t211: Double = ((Y1 * t58) * 2.0)
        let t212: Double = (((t209 + t210) + t211).addingProduct((-(Z1 * t55)), 2.0))
        let t213: Double = (t3 * 2.0)
        let t214: Double = ((Y1 * t40) * 2.0)
        let t215: Double = ((Z1 * t43) * 2.0)
        let t216: Double = (((t213 + t214) + t215).addingProduct((-(X1 * t38)), 2.0))
        jacs[0, 0] = (((-((((t26 * t65) * t93) * w1) * 2.0)).addingProduct((t14 * t65), (((((((((((((((((((((((((((((((((((((((((X1 * r2) * w2).addingProduct(((X1 * r1) * w1), 2.0)).addingProduct((X1 * r3), w3)).addingProduct((Y1 * r1), w2)).addingProduct((Z1 * r1), w3)).addingProduct(((r1 * t1) * w1), 2.0)).addingProduct(((r2 * t2) * w1), 2.0)).addingProduct(((r3 * t3) * w1), 2.0)).addingProduct(((Y1 * r3) * t5), t12)).addingProduct(((Y1 * r3) * t9), t10)).addingProduct((-((Z1 * r2) * t5)), t12)).addingProduct((-((Z1 * r2) * t9)), t10)).addingProduct((-((X1 * r2) * t12)), w2)).addingProduct((-((X1 * r3) * t12)), w3)).addingProduct((-((Y1 * r1) * t12)), w2)).addingProduct((((Y1 * r2) * t12) * w1), 2.0)).addingProduct((-((Z1 * r1) * t12)), w3)).addingProduct((((Z1 * r3) * t12) * w1), 2.0)).addingProduct((((Y1 * r3) * t5) * t10), t11)).addingProduct((-(((Z1 * r2) * t5) * t10)), t11)).addingProduct((((X1 * r2) * t12) * w1), w3)).addingProduct((-(((X1 * r3) * t12) * w1)), w2)).addingProduct((-(((Y1 * r1) * t12) * w1)), w3)).addingProduct((((Z1 * r1) * t12) * w1), w2)).addingProduct((-((((Y1 * r1) * t10) * t11) * w1)), w3)).addingProduct(((((Z1 * r1) * t10) * t11) * w1), w2)).addingProduct((-((((X1 * r1) * t6) * t10) * t11)), w1)).addingProduct((-((((X1 * r1) * t7) * t10) * t11)), w1)).addingProduct(((((X1 * r2) * t5) * t10) * t11), w2)).addingProduct(((((X1 * r3) * t5) * t10) * t11), w3)).addingProduct(((((Y1 * r1) * t5) * t10) * t11), w2)).addingProduct((-((((Y1 * r2) * t5) * t10) * t11)), w1)).addingProduct((-((((Y1 * r2) * t7) * t10) * t11)), w1)).addingProduct(((((Z1 * r1) * t5) * t10) * t11), w3)).addingProduct((-((((Z1 * r3) * t5) * t10) * t11)), w1)).addingProduct((-((((Z1 * r3) * t6) * t10) * t11)), w1)).addingProduct(((((X1 * r2) * t10) * t11) * w1), w3)).addingProduct((-((((X1 * r3) * t10) * t11) * w1)), w2)).addingProduct((((((Y1 * r3) * t10) * t11) * w1) * w2), w3)).addingProduct((((((Z1 * r2) * t10) * t11) * w1) * w2), w3)))).addingProduct((-(((t14 * t93) * t101) * ((t130.addingProduct((t15 * (((Y1 * ((((t46 + t47) + t48).addingProduct((-(t13 * t14)), w2)).addingProduct((-((t12 * t14) * w1)), w3))).addingProduct((-X1), t121)).addingProduct(Z1, ((((t35 + t36) + t37).addingProduct((-(t13 * t14)), w3)).addingProduct((-((t10 * t25) * w1)), w2))))), 2.0)).addingProduct((t18 * ((t135 + t137).addingProduct((-Y1), ((t132 + t133).addingProduct((-((t13 * t14) * w1)), 2.0))))), 2.0)))), (1.0 / 2.0)))
        jacs[0, 1] = (((-((((t26 * t65) * t93) * w2) * 2.0)).addingProduct((t14 * t65), (((((((((((((((((((((((((((((((((((((((((Y1 * r1) * w1).addingProduct((X1 * r2), w1)).addingProduct(((Y1 * r2) * w2), 2.0)).addingProduct((Y1 * r3), w3)).addingProduct((Z1 * r2), w3)).addingProduct(((r1 * t1) * w2), 2.0)).addingProduct(((r2 * t2) * w2), 2.0)).addingProduct(((r3 * t3) * w2), 2.0)).addingProduct((-((X1 * r3) * t6)), t12)).addingProduct((-((X1 * r3) * t9)), t10)).addingProduct(((Z1 * r1) * t6), t12)).addingProduct(((Z1 * r1) * t9), t10)).addingProduct((((X1 * r1) * t12) * w2), 2.0)).addingProduct((-((X1 * r2) * t12)), w1)).addingProduct((-((Y1 * r1) * t12)), w1)).addingProduct((-((Y1 * r3) * t12)), w3)).addingProduct((-((Z1 * r2) * t12)), w3)).addingProduct((((Z1 * r3) * t12) * w2), 2.0)).addingProduct((-(((X1 * r3) * t6) * t10)), t11)).addingProduct((((Z1 * r1) * t6) * t10), t11)).addingProduct((((X1 * r2) * t12) * w2), w3)).addingProduct((-(((Y1 * r1) * t12) * w2)), w3)).addingProduct((((Y1 * r3) * t12) * w1), w2)).addingProduct((-(((Z1 * r2) * t12) * w1)), w2)).addingProduct((-((((Y1 * r1) * t10) * t11) * w2)), w3)).addingProduct(((((Y1 * r3) * t10) * t11) * w1), w2)).addingProduct((-((((Z1 * r2) * t10) * t11) * w1)), w2)).addingProduct((-((((X1 * r1) * t6) * t10) * t11)), w2)).addingProduct(((((X1 * r2) * t6) * t10) * t11), w1)).addingProduct((-((((X1 * r1) * t7) * t10) * t11)), w2)).addingProduct(((((Y1 * r1) * t6) * t10) * t11), w1)).addingProduct((-((((Y1 * r2) * t5) * t10) * t11)), w2)).addingProduct((-((((Y1 * r2) * t7) * t10) * t11)), w2)).addingProduct(((((Y1 * r3) * t6) * t10) * t11), w3)).addingProduct((-((((Z1 * r3) * t5) * t10) * t11)), w2)).addingProduct(((((Z1 * r2) * t6) * t10) * t11), w3)).addingProduct((-((((Z1 * r3) * t6) * t10) * t11)), w2)).addingProduct(((((X1 * r2) * t10) * t11) * w2), w3)).addingProduct((((((X1 * r3) * t10) * t11) * w1) * w2), w3)).addingProduct((((((Z1 * r1) * t10) * t11) * w1) * w2), w3)))).addingProduct((-(((t14 * t93) * t101) * ((((t15 * ((t180 + t182).addingProduct((-X1), ((t177 + t178).addingProduct((-((t13 * t14) * w2)), 2.0))))) * 2.0).addingProduct((t18 * (((-(Y1 * t170)).addingProduct(Z1, (((((-t35) + t94) + t95) + t96).addingProduct((-(t13 * t14)), w3)))).addingProduct(X1, ((((t97 + t98) + t99).addingProduct((-(t13 * t14)), w1)).addingProduct((-((t10 * t25) * w2)), w3))))), 2.0)).addingProduct((t23 * ((t175.addingProduct(Y1, ((((t35 - t94) + t95) + t96).addingProduct((-(t13 * t14)), w3)))).addingProduct((-Z1), t173))), 2.0)))), (1.0 / 2.0)))
        jacs[0, 2] = (((-((((t26 * t65) * t93) * w3) * 2.0)).addingProduct((t14 * t65), (((((((((((((((((((((((((((((((((((((((((Y1 * r3) * w2).addingProduct((X1 * r3), w1)).addingProduct((Z1 * r1), w1)).addingProduct((Z1 * r2), w2)).addingProduct(((Z1 * r3) * w3), 2.0)).addingProduct(((r1 * t1) * w3), 2.0)).addingProduct(((r2 * t2) * w3), 2.0)).addingProduct(((r3 * t3) * w3), 2.0)).addingProduct(((X1 * r2) * t7), t12)).addingProduct(((X1 * r2) * t9), t10)).addingProduct((-((Y1 * r1) * t7)), t12)).addingProduct((-((Y1 * r1) * t9)), t10)).addingProduct((((X1 * r1) * t12) * w3), 2.0)).addingProduct((-((X1 * r3) * t12)), w1)).addingProduct((((Y1 * r2) * t12) * w3), 2.0)).addingProduct((-((Y1 * r3) * t12)), w2)).addingProduct((-((Z1 * r1) * t12)), w1)).addingProduct((-((Z1 * r2) * t12)), w2)).addingProduct((((X1 * r2) * t7) * t10), t11)).addingProduct((-(((Y1 * r1) * t7) * t10)), t11)).addingProduct((-(((X1 * r3) * t12) * w2)), w3)).addingProduct((((Y1 * r3) * t12) * w1), w3)).addingProduct((((Z1 * r1) * t12) * w2), w3)).addingProduct((-(((Z1 * r2) * t12) * w1)), w3)).addingProduct(((((Y1 * r3) * t10) * t11) * w1), w3)).addingProduct(((((Z1 * r1) * t10) * t11) * w2), w3)).addingProduct((-((((Z1 * r2) * t10) * t11) * w1)), w3)).addingProduct((-((((X1 * r1) * t6) * t10) * t11)), w3)).addingProduct((-((((X1 * r1) * t7) * t10) * t11)), w3)).addingProduct(((((X1 * r3) * t7) * t10) * t11), w1)).addingProduct((-((((Y1 * r2) * t5) * t10) * t11)), w3)).addingProduct((-((((Y1 * r2) * t7) * t10) * t11)), w3)).addingProduct(((((Y1 * r3) * t7) * t10) * t11), w2)).addingProduct(((((Z1 * r1) * t7) * t10) * t11), w1)).addingProduct(((((Z1 * r2) * t7) * t10) * t11), w2)).addingProduct((-((((Z1 * r3) * t5) * t10) * t11)), w3)).addingProduct((-((((Z1 * r3) * t6) * t10) * t11)), w3)).addingProduct((-((((X1 * r3) * t10) * t11) * w2)), w3)).addingProduct((((((X1 * r2) * t10) * t11) * w1) * w2), w3)).addingProduct((((((Y1 * r1) * t10) * t11) * w1) * w2), w3)))).addingProduct((-(((t14 * t93) * t101) * ((((t23 * (((Y1 * (((((-t46) + t113) + t114) + t115).addingProduct((-(t13 * t14)), w2))).addingProduct(X1, (((((-t97) + t112) + t116) + t117).addingProduct((-(t13 * t14)), w1)))).addingProduct((-Z1), t195))) * 2.0).addingProduct((t18 * (((-(Y1 * t198)).addingProduct(Z1, ((((t46 - t113) + t114) + t115).addingProduct((-(t13 * t14)), w2)))).addingProduct(X1, ((((t49 + t51) + t52) + t118).addingProduct((-(t7 * t10)), t25))))), 2.0)).addingProduct((t15 * ((t204.addingProduct(Z1, ((((t97 - t112) + t116) + t117).addingProduct((-(t13 * t14)), w1)))).addingProduct((-X1), ((t201 + t202).addingProduct((-((t13 * t14) * w3)), 2.0))))), 2.0)))), (1.0 / 2.0)))
        jacs[0, 3] = ((-((((t14 * t93) * t101) * t208) * (1.0 / 2.0))).addingProduct(r1, t65))
        jacs[0, 4] = ((-((((t14 * t93) * t101) * t212) * (1.0 / 2.0))).addingProduct(r2, t65))
        jacs[0, 5] = ((-((((t14 * t93) * t101) * t216) * (1.0 / 2.0))).addingProduct(r3, t65))
        jacs[1, 0] = (((-((((t14 * t101) * t167) * ((t130.addingProduct((t15 * (((Z1 * ((((t35 + t36) + t37) - t94) - t139)).addingProduct(Y1, ((((t46 + t47) + t48) - t113) - t138))).addingProduct((-X1), t121))), 2.0)).addingProduct((t18 * ((t135 + t137).addingProduct((-Y1), (((-t131) + t132) + t133)))), 2.0))) * (1.0 / 2.0))).addingProduct((t14 * t65), (((((((((((((((((((((((((((((((((((((((((X1 * s2) * w2).addingProduct(((X1 * s1) * w1), 2.0)).addingProduct((X1 * s3), w3)).addingProduct((Y1 * s1), w2)).addingProduct((Z1 * s1), w3)).addingProduct(((s1 * t1) * w1), 2.0)).addingProduct(((s2 * t2) * w1), 2.0)).addingProduct(((s3 * t3) * w1), 2.0)).addingProduct(((Y1 * s3) * t5), t12)).addingProduct(((Y1 * s3) * t9), t10)).addingProduct((-((Z1 * s2) * t5)), t12)).addingProduct((-((Z1 * s2) * t9)), t10)).addingProduct((-((X1 * s2) * t12)), w2)).addingProduct((-((X1 * s3) * t12)), w3)).addingProduct((-((Y1 * s1) * t12)), w2)).addingProduct((((Y1 * s2) * t12) * w1), 2.0)).addingProduct((-((Z1 * s1) * t12)), w3)).addingProduct((((Z1 * s3) * t12) * w1), 2.0)).addingProduct((((Y1 * s3) * t5) * t10), t11)).addingProduct((-(((Z1 * s2) * t5) * t10)), t11)).addingProduct((((X1 * s2) * t12) * w1), w3)).addingProduct((-(((X1 * s3) * t12) * w1)), w2)).addingProduct((-(((Y1 * s1) * t12) * w1)), w3)).addingProduct((((Z1 * s1) * t12) * w1), w2)).addingProduct(((((X1 * s2) * t10) * t11) * w1), w3)).addingProduct((-((((X1 * s3) * t10) * t11) * w1)), w2)).addingProduct((-((((Y1 * s1) * t10) * t11) * w1)), w3)).addingProduct(((((Z1 * s1) * t10) * t11) * w1), w2)).addingProduct((-((((X1 * s1) * t6) * t10) * t11)), w1)).addingProduct((-((((X1 * s1) * t7) * t10) * t11)), w1)).addingProduct(((((X1 * s2) * t5) * t10) * t11), w2)).addingProduct(((((X1 * s3) * t5) * t10) * t11), w3)).addingProduct(((((Y1 * s1) * t5) * t10) * t11), w2)).addingProduct((-((((Y1 * s2) * t5) * t10) * t11)), w1)).addingProduct((-((((Y1 * s2) * t7) * t10) * t11)), w1)).addingProduct(((((Z1 * s1) * t5) * t10) * t11), w3)).addingProduct((-((((Z1 * s3) * t5) * t10) * t11)), w1)).addingProduct((-((((Z1 * s3) * t6) * t10) * t11)), w1)).addingProduct((((((Y1 * s3) * t10) * t11) * w1) * w2), w3)).addingProduct((((((Z1 * s2) * t10) * t11) * w1) * w2), w3)))).addingProduct((-(((t26 * t65) * t167) * w1)), 2.0))
        jacs[1, 1] = (((-((((t26 * t65) * t167) * w2) * 2.0)).addingProduct((t14 * t65), (((((((((((((((((((((((((((((((((((((((((Y1 * s1) * w1).addingProduct((X1 * s2), w1)).addingProduct(((Y1 * s2) * w2), 2.0)).addingProduct((Y1 * s3), w3)).addingProduct((Z1 * s2), w3)).addingProduct(((s1 * t1) * w2), 2.0)).addingProduct(((s2 * t2) * w2), 2.0)).addingProduct(((s3 * t3) * w2), 2.0)).addingProduct((-((X1 * s3) * t6)), t12)).addingProduct((-((X1 * s3) * t9)), t10)).addingProduct(((Z1 * s1) * t6), t12)).addingProduct(((Z1 * s1) * t9), t10)).addingProduct((((X1 * s1) * t12) * w2), 2.0)).addingProduct((-((X1 * s2) * t12)), w1)).addingProduct((-((Y1 * s1) * t12)), w1)).addingProduct((-((Y1 * s3) * t12)), w3)).addingProduct((-((Z1 * s2) * t12)), w3)).addingProduct((((Z1 * s3) * t12) * w2), 2.0)).addingProduct((-(((X1 * s3) * t6) * t10)), t11)).addingProduct((((Z1 * s1) * t6) * t10), t11)).addingProduct((((X1 * s2) * t12) * w2), w3)).addingProduct((-(((Y1 * s1) * t12) * w2)), w3)).addingProduct((((Y1 * s3) * t12) * w1), w2)).addingProduct((-(((Z1 * s2) * t12) * w1)), w2)).addingProduct(((((X1 * s2) * t10) * t11) * w2), w3)).addingProduct((-((((Y1 * s1) * t10) * t11) * w2)), w3)).addingProduct(((((Y1 * s3) * t10) * t11) * w1), w2)).addingProduct((-((((Z1 * s2) * t10) * t11) * w1)), w2)).addingProduct((-((((X1 * s1) * t6) * t10) * t11)), w2)).addingProduct(((((X1 * s2) * t6) * t10) * t11), w1)).addingProduct((-((((X1 * s1) * t7) * t10) * t11)), w2)).addingProduct(((((Y1 * s1) * t6) * t10) * t11), w1)).addingProduct((-((((Y1 * s2) * t5) * t10) * t11)), w2)).addingProduct((-((((Y1 * s2) * t7) * t10) * t11)), w2)).addingProduct(((((Y1 * s3) * t6) * t10) * t11), w3)).addingProduct((-((((Z1 * s3) * t5) * t10) * t11)), w2)).addingProduct(((((Z1 * s2) * t6) * t10) * t11), w3)).addingProduct((-((((Z1 * s3) * t6) * t10) * t11)), w2)).addingProduct((((((X1 * s3) * t10) * t11) * w1) * w2), w3)).addingProduct((((((Z1 * s1) * t10) * t11) * w1) * w2), w3)))).addingProduct((-(((t14 * t101) * t167) * ((((t15 * ((t180 + t182).addingProduct((-X1), (((-t176) + t177) + t178)))) * 2.0).addingProduct((t18 * (((Z1 * (((((-t35) + t94) + t95) + t96) - t139)).addingProduct(X1, ((((t97 + t98) + t99) - t112) - t192))).addingProduct((-Y1), t170))), 2.0)).addingProduct((t23 * ((t175.addingProduct(Y1, ((((t35 - t94) + t95) + t96) - t139))).addingProduct((-Z1), t173))), 2.0)))), (1.0 / 2.0)))
        jacs[1, 2] = (((-((((t26 * t65) * t167) * w3) * 2.0)).addingProduct((t14 * t65), (((((((((((((((((((((((((((((((((((((((((Y1 * s3) * w2).addingProduct((X1 * s3), w1)).addingProduct((Z1 * s1), w1)).addingProduct((Z1 * s2), w2)).addingProduct(((Z1 * s3) * w3), 2.0)).addingProduct(((s1 * t1) * w3), 2.0)).addingProduct(((s2 * t2) * w3), 2.0)).addingProduct(((s3 * t3) * w3), 2.0)).addingProduct(((X1 * s2) * t7), t12)).addingProduct(((X1 * s2) * t9), t10)).addingProduct((-((Y1 * s1) * t7)), t12)).addingProduct((-((Y1 * s1) * t9)), t10)).addingProduct((((X1 * s1) * t12) * w3), 2.0)).addingProduct((-((X1 * s3) * t12)), w1)).addingProduct((((Y1 * s2) * t12) * w3), 2.0)).addingProduct((-((Y1 * s3) * t12)), w2)).addingProduct((-((Z1 * s1) * t12)), w1)).addingProduct((-((Z1 * s2) * t12)), w2)).addingProduct((((X1 * s2) * t7) * t10), t11)).addingProduct((-(((Y1 * s1) * t7) * t10)), t11)).addingProduct((-(((X1 * s3) * t12) * w2)), w3)).addingProduct((((Y1 * s3) * t12) * w1), w3)).addingProduct((((Z1 * s1) * t12) * w2), w3)).addingProduct((-(((Z1 * s2) * t12) * w1)), w3)).addingProduct((-((((X1 * s3) * t10) * t11) * w2)), w3)).addingProduct(((((Y1 * s3) * t10) * t11) * w1), w3)).addingProduct(((((Z1 * s1) * t10) * t11) * w2), w3)).addingProduct((-((((Z1 * s2) * t10) * t11) * w1)), w3)).addingProduct((-((((X1 * s1) * t6) * t10) * t11)), w3)).addingProduct((-((((X1 * s1) * t7) * t10) * t11)), w3)).addingProduct(((((X1 * s3) * t7) * t10) * t11), w1)).addingProduct((-((((Y1 * s2) * t5) * t10) * t11)), w3)).addingProduct((-((((Y1 * s2) * t7) * t10) * t11)), w3)).addingProduct(((((Y1 * s3) * t7) * t10) * t11), w2)).addingProduct(((((Z1 * s1) * t7) * t10) * t11), w1)).addingProduct(((((Z1 * s2) * t7) * t10) * t11), w2)).addingProduct((-((((Z1 * s3) * t5) * t10) * t11)), w3)).addingProduct((-((((Z1 * s3) * t6) * t10) * t11)), w3)).addingProduct((((((X1 * s2) * t10) * t11) * w1) * w2), w3)).addingProduct((((((Y1 * s1) * t10) * t11) * w1) * w2), w3)))).addingProduct((-(((t14 * t101) * t167) * ((((t23 * (((Y1 * (((((-t46) + t113) + t114) + t115) - t138)).addingProduct(X1, (((((-t97) + t112) + t116) + t117) - t192))).addingProduct((-Z1), t195))) * 2.0).addingProduct((t18 * (((-(Y1 * t198)).addingProduct(Z1, ((((t46 - t113) + t114) + t115) - t138))).addingProduct(X1, ((((t49 + t51) + t52) + t118) - t199)))), 2.0)).addingProduct((t15 * ((t204.addingProduct(Z1, ((((t97 - t112) + t116) + t117) - t192))).addingProduct((-X1), (((-t200) + t201) + t202)))), 2.0)))), (1.0 / 2.0)))
        jacs[1, 3] = ((-((((t14 * t101) * t167) * t208) * (1.0 / 2.0))).addingProduct(s1, t65))
        jacs[1, 4] = ((-((((t14 * t101) * t167) * t212) * (1.0 / 2.0))).addingProduct(s2, t65))
        jacs[1, 5] = ((-((((t14 * t101) * t167) * t216) * (1.0 / 2.0))).addingProduct(s3, t65))
    }
}

// MARK: - Helpers (Eigen expressions)

/// Eigen's A^T * B for 3x3 double (a transposed left operand is row-major: each coefficient is the
/// linear redux (p0 + p1) + p2 without FMA).
private func mlpMul3TN(_ A: Matrix3d, _ B: Matrix3d) -> Matrix3d {
    var C = Matrix3d()
    for c in 0..<3 {
        for r in 0..<3 {
            let p0 = A[r: 0, c: r] * B[r: 0, c: c]
            let p1 = A[r: 1, c: r] * B[r: 1, c: c]
            let p2 = A[r: 2, c: r] * B[r: 2, c: c]
            C[r: r, c: c] = (p0 + p1) + p2
        }
    }
    return C
}

/// Eigen's Matrix3d::determinant() (Eigen 3.4.0 LU/Determinant.h, determinant_impl<3>): the expansion
/// along row 0, h(a, b, c) = m(0,a) * (m(1,b)*m(2,c) - m(1,c)*m(2,b)) with the 2x2 minor contracted
/// to fma(m(1,b), m(2,c), -(m(1,c)*m(2,b))), and (h(0,1,2) - h(1,0,2)) + h(2,0,1) not contracted.
/// (Only its sign is used here.)
private func mlpDeterminant(_ m: Matrix3d) -> Double {
    func h(_ a: Int, _ b: Int, _ c: Int) -> Double {
        m[r: 0, c: a] * (-(m[r: 1, c: c] * m[r: 2, c: b])).addingProduct(m[r: 1, c: b], m[r: 2, c: c])
    }
    return (h(0, 1, 2) - h(1, 0, 2)) + h(2, 0, 1)
}

/// Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(A) (ComputeEigenvectors; Eigen 3.4.0
/// Eigenvalues/SelfAdjointEigenSolver.h and Tridiagonalization.h), operation by operation: the lower
/// triangle scaled by its largest |entry|, the closed-form 3x3 Householder tridiagonalisation
/// (tridiagonalization_inplace_selector<MatrixType, 3, false>), the implicit symmetric QR steps with
/// Wilkinson shift (tridiagonal_qr_step: makeGivens, the bulge chase, Q = Q * G as a column rotation),
/// at most 30 * n iterations, the selection sort of the eigenvalues in increasing order (first
/// minimum) and the scaling back. Scalar expressions are contracted as clang does (a*b + c*d is
/// fma(a, b, c*d), a*b - c*d is fma(a, b, -(c*d)), c + a*b is fma(a, b, c)); calls such as abs2(t)
/// and hypot are not contracted with the surrounding expression.
private func mlpSelfAdjointEigenSolver3d(_ A: Matrix3d) -> (eigenvalues: Vector3d, eigenvectors: Matrix3d) {
    let n = 3
    // mat = matrix.triangularView<Lower>(); scale = mat.cwiseAbs().maxCoeff()
    var mat = [[Double]](repeating: [0, 0, 0], count: 3)   // mat[r][c]
    var scale = 0.0
    for c in 0..<3 { for r in c..<3 {
        mat[r][c] = A[r: r, c: c]
    } }
    for c in 0..<3 { for r in 0..<3 { let v = abs(mat[r][c]); if v > scale || v.isNaN { scale = v } } }
    if scale == 0 { scale = 1 }
    for c in 0..<3 { for r in c..<3 { mat[r][c] = mat[r][c] / scale } }

    // tridiagonalization_inplace (3x3, real)
    var diag = [Double](repeating: 0, count: 3)
    var subdiag = [Double](repeating: 0, count: 2)
    var Q = [[Double]](repeating: [0, 0, 0], count: 3)    // Q[r][c], the eigenvector matrix
    diag[0] = mat[0][0]
    let v1norm2 = mat[2][0] * mat[2][0]
    if v1norm2 <= Double.leastNormalMagnitude {
        diag[1] = mat[1][1]
        diag[2] = mat[2][2]
        subdiag[0] = mat[1][0]
        subdiag[1] = mat[2][1]
        Q = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    } else {
        let beta = (mat[1][0] * mat[1][0] + v1norm2).squareRoot()
        let invBeta = 1 / beta
        let m01 = mat[1][0] * invBeta
        let m02 = mat[2][0] * invBeta
        // 2*m01*mat(2,1) + m02*(mat(2,2) - mat(1,1)) -> fma(2*m01, mat(2,1), m02*(mat(2,2) - mat(1,1)))
        let q = (m02 * (mat[2][2] - mat[1][1])).addingProduct(2 * m01, mat[2][1])
        diag[1] = mat[1][1].addingProduct(m02, q)
        diag[2] = mat[2][2].addingProduct(-m02, q)
        subdiag[0] = beta
        subdiag[1] = mat[2][1].addingProduct(-m01, q)
        Q = [[1, 0, 0], [0, m01, m02], [0, m02, -m01]]
    }

    // computeFromTridiagonal_impl
    let maxIterations = 30
    var end = n - 1
    var start = 0
    var iter = 0
    let considerAsZero = Double.leastNormalMagnitude
    let precision_inv = 1 / Double.ulpOfOne
    while end > 0 {
        for i in start..<end {
            if abs(subdiag[i]) < considerAsZero {
                subdiag[i] = 0
            } else {
                let scaled_subdiag = precision_inv * subdiag[i]
                if scaled_subdiag * scaled_subdiag <= (abs(diag[i]) + abs(diag[i + 1])) {
                    subdiag[i] = 0
                }
            }
        }
        while end > 0 && subdiag[end - 1] == 0 {
            end -= 1
        }
        if end <= 0 { break }
        iter += 1
        if iter > maxIterations * n { break }
        start = end - 1
        while start > 0 && subdiag[start - 1] != 0 {
            start -= 1
        }

        // tridiagonal_qr_step: Wilkinson shift
        let td = (diag[end - 1] - diag[end]) * 0.5
        let e = subdiag[end - 1]
        var mu = diag[end]
        if td == 0 {
            mu -= abs(e)
        } else if e != 0 {
            let e2 = e * e
            // numext::hypot(td, e) = positive_real_hypot(|td|, |e|): p * sqrt(1 + qp*qp) -> fma(qp, qp, 1)
            let atd = abs(td), ae = abs(e)
            var h: Double
            if atd.isInfinite || ae.isInfinite {
                h = .infinity
            } else if atd.isNaN || ae.isNaN {
                h = .nan
            } else {
                let pp = atd < ae ? ae : atd
                if pp == 0 {
                    h = 0
                } else {
                    let qp = (ae < atd ? ae : atd) / pp
                    h = pp * (1.0).addingProduct(qp, qp).squareRoot()
                }
            }
            if e2 == 0 {
                mu -= e / ((td + (td > 0 ? h : -h)) / e)
            } else {
                mu -= e2 / (td + (td > 0 ? h : -h))
            }
        }
        var x = diag[start] - mu
        var z = subdiag[start]
        var k = start
        while k < end && z != 0 {
            // rot.makeGivens(x, z)
            var c: Double, s: Double
            if z == 0 {
                c = x < 0 ? -1 : 1
                s = 0
            } else if x == 0 {
                c = 0
                s = z < 0 ? 1 : -1
            } else if abs(x) > abs(z) {
                let t = z / x
                var u = (1 + t * t).squareRoot()
                if x < 0 { u = -u }
                c = 1 / u
                s = -t * c
            } else {
                let t = x / z
                var u = (1 + t * t).squareRoot()
                if z < 0 { u = -u }
                s = -1 / u
                c = -t * s
            }
            // T = G' T G
            let dk = diag[k], sk = subdiag[k], dk1 = diag[k + 1]
            let sdk = (c * sk).addingProduct(s, dk)
            let dkp1 = (c * dk1).addingProduct(s, sk)
            let inner1 = (-(s * sk)).addingProduct(c, dk)
            let inner2 = (-(s * dk1)).addingProduct(c, sk)
            diag[k] = (-(s * inner2)).addingProduct(c, inner1)
            diag[k + 1] = (c * dkp1).addingProduct(s, sdk)
            subdiag[k] = (-(s * dkp1)).addingProduct(c, sdk)
            if k > start {
                subdiag[k - 1] = (-(s * z)).addingProduct(c, subdiag[k - 1])
            }
            x = subdiag[k]
            if k < end - 1 {
                z = -s * subdiag[k + 1]
                subdiag[k + 1] = c * subdiag[k + 1]
            }
            // q.applyOnTheRight(k, k+1, rot): columns k, k+1 rotated with rot.transpose() = (c, -s):
            // x' = c*x - s*y -> fma(c, x, (-s)*y); y' = s*x + c*y -> fma(s, x, c*y)
            if !(c == 1 && s == 0) {
                for r in 0..<3 {
                    let xi = Q[r][k], yi = Q[r][k + 1]
                    Q[r][k] = ((-s) * yi).addingProduct(c, xi)
                    Q[r][k + 1] = (c * yi).addingProduct(s, xi)
                }
            }
            k += 1
        }
    }
    // sort in increasing order (only if converged)
    if iter <= maxIterations * n {
        for i in 0..<(n - 1) {
            var kmin = 0
            var vmin = diag[i]
            for j in 1..<(n - i) where diag[i + j] < vmin { vmin = diag[i + j]; kmin = j }
            if kmin > 0 {
                diag.swapAt(i, kmin + i)
                for r in 0..<3 { Q[r].swapAt(i, kmin + i) }
            }
        }
    }
    var evec = Matrix3d()
    for r in 0..<3 { for c in 0..<3 { evec[r: r, c: c] = Q[r][c] } }
    return (Vector3d(diag[0] * scale, diag[1] * scale, diag[2] * scale), evec)
}

/// Eigen::JacobiSVD<Eigen::MatrixXd>(MatrixXd(tmp), ComputeFullU | ComputeFullV) of a 3x3 matrix
/// (eigenJacobiSVD, TwoViewReconstruction.swift): matrixU() and matrixV() as MatrixXd.
private func mlpJacobiSVD3d(_ m: Matrix3d) -> (U: MatrixXd, V: MatrixXd) {
    var a = [Double](repeating: 0, count: 9)
    for c in 0..<3 { for r in 0..<3 { a[c * 3 + r] = m[r: r, c: c] } }
    let svd = eigenJacobiSVD(a, 3, 3, computeU: true)
    var U = MatrixXd(3, 3), V = MatrixXd(3, 3)
    for c in 0..<3 { for r in 0..<3 { U[r, c] = svd.u(r, c); V[r, c] = svd.v(r, c) } }
    return (U, V)
}

/// nullspaces[i].col(c).transpose() * ptCam
private func mlpNullspaceDot(_ ns: MatrixXd, _ c: Int, _ v: Vector3d) -> Double {
    let p0 = ns[0, c] * v[0]
    let p1 = ns[1, c] * v[1]
    let p2 = ns[2, c] * v[2]
    return (p0 + p1) + p2
}

/// x.array().abs().maxCoeff()
private func mlpMaxAbs(_ x: MatrixXd) -> Double {
    var res = abs(x.data[0])
    for i in 1..<max(1, x.data.count) where abs(x.data[i]) > res { res = abs(x.data[i]) }
    return res
}
/// x.array().abs().minCoeff()
private func mlpMinAbs(_ x: MatrixXd) -> Double {
    var res = abs(x.data[0])
    for i in 1..<max(1, x.data.count) where abs(x.data[i]) < res { res = abs(x.data[i]) }
    return res
}

/// Eigen::FullPivHouseholderQR<Matrix3d>(A).rank() (QR/FullPivHouseholderQR.h: computeInPlace, rank), scalar port.
private func mlpFullPivHouseholderQRRank(_ A: Matrix3d) -> Int {
    var qr = A
    let rows = 3, cols = 3, size = 3
    var hCoeffs = [Double](repeating: 0, count: size)
    let precision = Double.ulpOfOne * Double(size)
    var biggest = 0.0
    var nonzeroPivots = size // the generic case is that in which all pivots are nonzero (invertible case)
    var maxpivot = 0.0
    for k in 0..<size {
        // the biggest |coefficient| of the bottom right corner (first one in column-major order)
        var rb = k, cb = k
        var score = abs(qr[r: k, c: k])
        for c in k..<cols {
            for r in k..<rows where abs(qr[r: r, c: c]) > score {
                score = abs(qr[r: r, c: c]); rb = r; cb = c
            }
        }
        let biggest_in_corner = abs(qr[r: rb, c: cb])
        if k == 0 { biggest = biggest_in_corner }

        // if the corner is negligible, then we have less than full rank, and we can finish early
        if biggest_in_corner <= biggest * precision { // isMuchSmallerThan
            nonzeroPivots = k
            for i in k..<size { hCoeffs[i] = 0 }
            break
        }
        if k != rb {
            for c in k..<cols { let t = qr[r: k, c: c]; qr[r: k, c: c] = qr[r: rb, c: c]; qr[r: rb, c: c] = t }
        }
        if k != cb {
            let t = qr[cb]; qr[cb] = qr[k]; qr[k] = t
        }
        // makeHouseholderInPlace of col(k).tail(rows - k)
        let n = rows - k
        var tailSqNorm = 0.0
        if n > 1 {
            tailSqNorm = qr[r: k + 1, c: k] * qr[r: k + 1, c: k]
            for i in 2..<max(2, n) { tailSqNorm = tailSqNorm + qr[r: k + i, c: k] * qr[r: k + i, c: k] }
        }
        let c0 = qr[r: k, c: k]
        var beta: Double
        var tau: Double
        if tailSqNorm <= Double.leastNormalMagnitude {
            tau = 0
            beta = c0
            for i in 1..<max(1, n) { qr[r: k + i, c: k] = 0 }
        } else {
            beta = (c0 * c0 + tailSqNorm).squareRoot()
            if c0 >= 0 { beta = -beta }
            for i in 1..<n { qr[r: k + i, c: k] = qr[r: k + i, c: k] / (c0 - beta) }
            tau = (beta - c0) / beta
        }
        hCoeffs[k] = tau
        qr[r: k, c: k] = beta
        // remember the maximum absolute value of diagonal coefficients
        if abs(beta) > maxpivot { maxpivot = abs(beta) }
        // applyHouseholderOnTheLeft on the bottom right corner (rows - k, cols - k - 1)
        if k + 1 < cols {
            for c in (k + 1)..<cols {
                if n == 1 {
                    qr[r: k, c: c] = qr[r: k, c: c] * (1 - tau)
                } else if tau != 0 {
                    var tmp = qr[r: k, c: c]
                    for i in 1..<n { tmp += qr[r: k + i, c: k] * qr[r: k + i, c: c] }
                    qr[r: k, c: c] -= tau * tmp
                    for i in 1..<n { qr[r: k + i, c: c] -= (tau * qr[r: k + i, c: k]) * tmp }
                }
            }
        }
    }
    // rank(): the number of diagonal entries above maxpivot * threshold
    let premultiplied_threshold = abs(maxpivot) * (Double.ulpOfOne * Double(size))
    var result = 0
    for i in 0..<nonzeroPivots where abs(qr[r: i, c: i]) > premultiplied_threshold { result += 1 }
    return result
}
