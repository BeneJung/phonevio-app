//
//  TwoViewReconstruction.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's TwoViewReconstruction (src/TwoViewReconstruction.cc,
//  include/TwoViewReconstruction.h, commit 4452a3c): Reconstruct (the RANSAC sets drawn with
//  DUtils::Random after SeedRandOnce(0)), FindHomography, FindFundamental, ComputeH21, ComputeF21,
//  CheckHomography, CheckFundamental, ReconstructF, ReconstructH, Normalize, CheckRT, DecomposeE.
//  Changes: cv::KeyPoint -> ORBKeyPoint, cv::Point2f/3f -> SIMD2/SIMD3<Float>. The C++ runs
//  FindHomography and FindFundamental in two std::threads; here they run one after the other (they
//  share no state).
//  Eigen's decompositions are ported operation by operation (Eigen 3.4.0), not replaced by LAPACK
//  (an exception to PORTING.md section 3, because the 8-point null vectors decide the RANSAC
//  hypotheses: with LAPACK sgesvd the per-iteration H differed by up to 2e-5, T21 by 2e-4 and the
//  triangulated points by 5e-4): eigenJacobiSVD is JacobiSVD<MatrixXf> with its
//  ColPivHouseholderQR preconditioner (ComputeH21: 2N x 9, ComputeF21: N x 9; ColPivHouseholderQR,
//  HouseholderSequence::evalTo, the row-major GEMV and redux kernels, the two-sided Jacobi sweeps),
//  and with the same code JacobiSVD<Matrix3f> (ComputeF21's rank-2 step, ReconstructH, DecomposeE).
//  It is generic over Float / Double and also used by MLPnPsolver.swift (JacobiSVD<MatrixXd>).
//  Matrix3f::determinant() follows Eigen 3.4.0's expansion along row 0.
//  Arithmetic follows the C++ expression by expression: float expressions are contracted as clang
//  does (a*b + c*d is fma(a, b, c*d), see PORTING.md), `1.0/x` and the double literals (0.7*maxGood,
//  1.00001, 0.99998, CV_PI) are evaluated in double, 3x3 products use lieMatMul (A^T * B and
//  -R^T * t the plain sums of Eigen's row-major kernel). Reconstruct returns false for fewer than 8
//  matches (the C++ then indexes an empty vector). Where GeometricTools::Triangulate returns false
//  (point at infinity) the C++ keeps an uninitialised p3dC1; here it is NaN, so the point is
//  skipped. ReconstructH, as in the C++, does not assign vP3D. When no RANSAC iteration scores above
//  0, FindHomography / FindFundamental leave H21 / F21 unassigned (uninitialised in the C++, zero
//  here).
//  Verified bit for bit against the original C++ (scripts/oss_check/geometry-solvers: real ORB
//  keypoints and SearchForInitialization matches of 40 frame pairs from 4 recordings): Reconstruct
//  (flag, T21, vP3D, vbTriangulated), the RANSAC sets, all 8000 ComputeH21 / ComputeF21 hypotheses
//  with their CheckHomography / CheckFundamental scores and inliers, FindHomography / FindFundamental,
//  Normalize, DecomposeE, CheckRT, ReconstructF and ReconstructH; eigenJacobiSVD also on 2600 random
//  matrices (16x9, 8x9, square 2..9) against the library's JacobiSVD<MatrixXf>::compute.
//  Kept guards (port deviations that act only where the C++ is undefined): Reconstruct returns
//  false for fewer than 8 matches and when SH + SF == 0 (the C++ would divide 0/0 for RH), and
//  CheckRT skips a point whose triangulation is not finite (see above).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (JacobiSVD, ColPivHouseholderQR, HouseholderSequence, Jacobi rotations, the GEMV and redux
//  kernels, the 3x3 determinant): MPL 2.0, Copyright (C) 2008-2011 Gael Guennebaud, Benoit Jacob and
//  others.
//

import Foundation
import simd

final class TwoViewReconstruction {
    typealias Match = (Int, Int)

    var mvKeys1: [ORBKeyPoint] = []
    var mvKeys2: [ORBKeyPoint] = []
    var mvMatches12: [Match] = []
    var mvbMatched1: [Bool] = []
    var mK: Matrix3f
    var mSigma: Float
    var mSigma2: Float
    var mMaxIterations: Int
    /// Ransac sets (8 indices each)
    var mvSets: [[Int]] = []

    /// TwoViewReconstruction(const Eigen::Matrix3f& k, float sigma = 1.0, int iterations = 200)
    init(_ k: Matrix3f, _ sigma: Float = 1.0, _ iterations: Int = 200) {
        mK = k
        mSigma = sigma
        mSigma2 = sigma * sigma
        mMaxIterations = iterations
    }

    /// TwoViewReconstruction::Reconstruct
    func Reconstruct(_ vKeys1: [ORBKeyPoint], _ vKeys2: [ORBKeyPoint], _ vMatches12: [Int],
                     _ T21: inout Sophus.SE3f, _ vP3D: inout [Point3f], _ vbTriangulated: inout [Bool]) -> Bool {
        mvKeys1.removeAll()
        mvKeys2.removeAll()

        mvKeys1 = vKeys1
        mvKeys2 = vKeys2

        // Fill structures with current keypoints and matches with reference frame
        // Reference Frame: 1, Current Frame: 2
        mvMatches12.removeAll()
        mvMatches12.reserveCapacity(mvKeys2.count)
        mvbMatched1 = [Bool](repeating: false, count: mvKeys1.count)
        for i in 0..<vMatches12.count {
            if vMatches12[i] >= 0 {
                mvMatches12.append((i, vMatches12[i]))
                mvbMatched1[i] = true
            } else {
                mvbMatched1[i] = false
            }
        }

        let N = mvMatches12.count
        // (the C++ would index an empty vAvailableIndices for fewer than 8 matches)
        if N < 8 { return false }

        // Indices for minimum set selection
        var vAllIndices: [Int] = []
        vAllIndices.reserveCapacity(N)
        var vAvailableIndices: [Int] = []

        for i in 0..<N {
            vAllIndices.append(i)
        }

        // Generate sets of 8 points for each RANSAC iteration
        mvSets = [[Int]](repeating: [Int](repeating: 0, count: 8), count: mMaxIterations)

        DUtils.Random.SeedRandOnce(0)

        for it in 0..<mMaxIterations {
            vAvailableIndices = vAllIndices

            // Select a minimum set
            for j in 0..<8 {
                let randi = DUtils.Random.RandomInt(0, vAvailableIndices.count - 1)
                let idx = vAvailableIndices[randi]

                mvSets[it][j] = idx

                vAvailableIndices[randi] = vAvailableIndices[vAvailableIndices.count - 1]
                vAvailableIndices.removeLast()
            }
        }

        // The C++ computes a fundamental matrix and a homography in two threads; here one after the other
        var vbMatchesInliersH: [Bool] = [], vbMatchesInliersF: [Bool] = []
        var SH: Float = 0, SF: Float = 0
        var H = Matrix3f(), F = Matrix3f()

        FindHomography(&vbMatchesInliersH, &SH, &H)
        FindFundamental(&vbMatchesInliersF, &SF, &F)

        // Compute ratio of scores
        if SH + SF == 0.0 { return false }
        let RH = SH / (SH + SF)

        let minParallax: Float = 1.0

        // Try to reconstruct from homography or fundamental depending on the ratio (0.40-0.45)
        if Double(RH) > 0.50 { // if(RH>0.40)
            return ReconstructH(&vbMatchesInliersH, H, mK, &T21, &vP3D, &vbTriangulated, minParallax, 50)
        } else { // if(pF_HF>0.6)
            return ReconstructF(&vbMatchesInliersF, F, mK, &T21, &vP3D, &vbTriangulated, minParallax, 50)
        }
    }

    /// TwoViewReconstruction::FindHomography
    func FindHomography(_ vbMatchesInliers: inout [Bool], _ score: inout Float, _ H21: inout Matrix3f) {
        // Number of putative matches
        let N = mvMatches12.count

        // Normalize coordinates
        var vPn1: [Point2f] = [], vPn2: [Point2f] = []
        var T1 = Matrix3f(), T2 = Matrix3f()
        Normalize(mvKeys1, &vPn1, &T1)
        Normalize(mvKeys2, &vPn2, &T2)
        let T2inv = eigenInverse(T2)

        // Best Results variables
        score = 0.0
        vbMatchesInliers = [Bool](repeating: false, count: N)

        // Iteration variables
        var vPn1i = [Point2f](repeating: Point2f(0, 0), count: 8)
        var vPn2i = [Point2f](repeating: Point2f(0, 0), count: 8)
        var H21i = Matrix3f(), H12i = Matrix3f()
        var vbCurrentInliers = [Bool](repeating: false, count: N)
        var currentScore: Float

        // Perform all RANSAC iterations and save the solution with highest score
        for it in 0..<mMaxIterations {
            // Select a minimum set
            for j in 0..<8 {
                let idx = mvSets[it][j]

                vPn1i[j] = vPn1[mvMatches12[idx].0]
                vPn2i[j] = vPn2[mvMatches12[idx].1]
            }

            let Hn = ComputeH21(vPn1i, vPn2i)
            H21i = lieMatMul(lieMatMul(T2inv, Hn), T1)
            H12i = eigenInverse(H21i)

            currentScore = CheckHomography(H21i, H12i, &vbCurrentInliers, mSigma)

            if currentScore > score {
                H21 = H21i
                vbMatchesInliers = vbCurrentInliers
                score = currentScore
            }
        }
    }

    /// TwoViewReconstruction::FindFundamental
    func FindFundamental(_ vbInliers: inout [Bool], _ score: inout Float, _ F21: inout Matrix3f) {
        // Number of putative matches (the C++ reads the size of the caller's, still empty, vector)
        let N = vbInliers.count

        // Normalize coordinates
        var vPn1: [Point2f] = [], vPn2: [Point2f] = []
        var T1 = Matrix3f(), T2 = Matrix3f()
        Normalize(mvKeys1, &vPn1, &T1)
        Normalize(mvKeys2, &vPn2, &T2)
        let T2t = T2.transpose

        // Best Results variables
        score = 0.0
        vbInliers = [Bool](repeating: false, count: N)

        // Iteration variables
        var vPn1i = [Point2f](repeating: Point2f(0, 0), count: 8)
        var vPn2i = [Point2f](repeating: Point2f(0, 0), count: 8)
        var F21i = Matrix3f()
        var vbCurrentInliers = [Bool](repeating: false, count: N)
        var currentScore: Float

        // Perform all RANSAC iterations and save the solution with highest score
        for it in 0..<mMaxIterations {
            // Select a minimum set
            for j in 0..<8 {
                let idx = mvSets[it][j]

                vPn1i[j] = vPn1[mvMatches12[idx].0]
                vPn2i[j] = vPn2[mvMatches12[idx].1]
            }

            let Fn = ComputeF21(vPn1i, vPn2i)

            // T2t * Fn * T1: T2t is a copy of the transpose (a plain, column-major matrix)
            F21i = lieMatMul(lieMatMul(T2t, Fn), T1)

            currentScore = CheckFundamental(F21i, &vbCurrentInliers, mSigma)

            if currentScore > score {
                F21 = F21i
                vbInliers = vbCurrentInliers
                score = currentScore
            }
        }
    }

    /// TwoViewReconstruction::ComputeH21
    func ComputeH21(_ vP1: [Point2f], _ vP2: [Point2f]) -> Matrix3f {
        let N = vP1.count

        var A = MatrixXf(2 * N, 9)

        for i in 0..<N {
            let u1 = vP1[i].x
            let v1 = vP1[i].y
            let u2 = vP2[i].x
            let v2 = vP2[i].y

            A[2 * i, 0] = 0.0
            A[2 * i, 1] = 0.0
            A[2 * i, 2] = 0.0
            A[2 * i, 3] = -u1
            A[2 * i, 4] = -v1
            A[2 * i, 5] = -1
            A[2 * i, 6] = v2 * u1
            A[2 * i, 7] = v2 * v1
            A[2 * i, 8] = v2

            A[2 * i + 1, 0] = u1
            A[2 * i + 1, 1] = v1
            A[2 * i + 1, 2] = 1
            A[2 * i + 1, 3] = 0.0
            A[2 * i + 1, 4] = 0.0
            A[2 * i + 1, 5] = 0.0
            A[2 * i + 1, 6] = -u2 * u1
            A[2 * i + 1, 7] = -u2 * v1
            A[2 * i + 1, 8] = -u2
        }

        // Eigen::JacobiSVD<Eigen::MatrixXf> svd(A, Eigen::ComputeFullV)
        let svd = eigenJacobiSVD(A.data, 2 * N, 9, computeU: false)

        // Eigen::Matrix<float,3,3,Eigen::RowMajor> H(svd.matrixV().col(8).data())
        var H = Matrix3f()
        for r in 0..<3 { for c in 0..<3 { H[r: r, c: c] = svd.v(r * 3 + c, 8) } }

        return H
    }

    /// TwoViewReconstruction::ComputeF21
    func ComputeF21(_ vP1: [Point2f], _ vP2: [Point2f]) -> Matrix3f {
        let N = vP1.count

        var A = MatrixXf(N, 9)

        for i in 0..<N {
            let u1 = vP1[i].x
            let v1 = vP1[i].y
            let u2 = vP2[i].x
            let v2 = vP2[i].y

            A[i, 0] = u2 * u1
            A[i, 1] = u2 * v1
            A[i, 2] = u2
            A[i, 3] = v2 * u1
            A[i, 4] = v2 * v1
            A[i, 5] = v2
            A[i, 6] = u1
            A[i, 7] = v1
            A[i, 8] = 1
        }

        // Eigen::JacobiSVD<Eigen::MatrixXf> svd(A, Eigen::ComputeFullU | Eigen::ComputeFullV)
        // (matrixU() is requested too but does not influence matrixV(); it is not formed here)
        let svd = eigenJacobiSVD(A.data, N, 9, computeU: false)

        var Fpre = Matrix3f()
        for r in 0..<3 { for c in 0..<3 { Fpre[r: r, c: c] = svd.v(r * 3 + c, 8) } }

        // Eigen::JacobiSVD<Eigen::Matrix3f> svd2(Fpre, Eigen::ComputeFullU | Eigen::ComputeFullV)
        let svd2 = twvJacobiSVD3f(Fpre)
        let U = svd2.U
        let V = svd2.V

        var w = Vector3f(svd2.singularValues[0], svd2.singularValues[1], svd2.singularValues[2])
        w[2] = 0

        // svd2.matrixU() * Eigen::DiagonalMatrix<float,3>(w) * svd2.matrixV().transpose()
        var UD = Matrix3f()
        for c in 0..<3 { for r in 0..<3 { UD[r: r, c: c] = U[r: r, c: c] * w[c] } }
        return lieMatMul(UD, V.transpose)
    }

    /// TwoViewReconstruction::CheckHomography
    func CheckHomography(_ H21: Matrix3f, _ H12: Matrix3f, _ vbMatchesInliers: inout [Bool], _ sigma: Float) -> Float {
        let N = mvMatches12.count

        let h11 = H21[r: 0, c: 0]
        let h12 = H21[r: 0, c: 1]
        let h13 = H21[r: 0, c: 2]
        let h21 = H21[r: 1, c: 0]
        let h22 = H21[r: 1, c: 1]
        let h23 = H21[r: 1, c: 2]
        let h31 = H21[r: 2, c: 0]
        let h32 = H21[r: 2, c: 1]
        let h33 = H21[r: 2, c: 2]

        let h11inv = H12[r: 0, c: 0]
        let h12inv = H12[r: 0, c: 1]
        let h13inv = H12[r: 0, c: 2]
        let h21inv = H12[r: 1, c: 0]
        let h22inv = H12[r: 1, c: 1]
        let h23inv = H12[r: 1, c: 2]
        let h31inv = H12[r: 2, c: 0]
        let h32inv = H12[r: 2, c: 1]
        let h33inv = H12[r: 2, c: 2]

        // vector<bool>::resize(N): new elements false
        if vbMatchesInliers.count > N { vbMatchesInliers.removeLast(vbMatchesInliers.count - N) }
        while vbMatchesInliers.count < N { vbMatchesInliers.append(false) }

        var score: Float = 0

        let th: Float = Float(5.991)

        let invSigmaSquare = Float(1.0 / Double(sigma * sigma))

        for i in 0..<N {
            var bIn = true

            let kp1 = mvKeys1[mvMatches12[i].0]
            let kp2 = mvKeys2[mvMatches12[i].1]

            let u1 = kp1.x
            let v1 = kp1.y
            let u2 = kp2.x
            let v2 = kp2.y

            // Reprojection error in first image
            // x2in1 = H12*x2

            // h31inv*u2+h32inv*v2+h33inv -> fma(h31inv, u2, h32inv*v2) + h33inv
            let w2in1inv = Float(1.0 / Double((h32inv * v2).addingProduct(h31inv, u2) + h33inv))
            let u2in1 = ((h12inv * v2).addingProduct(h11inv, u2) + h13inv) * w2in1inv
            let v2in1 = ((h22inv * v2).addingProduct(h21inv, u2) + h23inv) * w2in1inv

            // (u1-u2in1)*(u1-u2in1)+(v1-v2in1)*(v1-v2in1)
            let squareDist1 = ((v1 - v2in1) * (v1 - v2in1)).addingProduct(u1 - u2in1, u1 - u2in1)

            let chiSquare1 = squareDist1 * invSigmaSquare

            if chiSquare1 > th {
                bIn = false
            } else {
                score += th - chiSquare1
            }

            // Reprojection error in second image
            // x1in2 = H21*x1

            let w1in2inv = Float(1.0 / Double((h32 * v1).addingProduct(h31, u1) + h33))
            let u1in2 = ((h12 * v1).addingProduct(h11, u1) + h13) * w1in2inv
            let v1in2 = ((h22 * v1).addingProduct(h21, u1) + h23) * w1in2inv

            let squareDist2 = ((v2 - v1in2) * (v2 - v1in2)).addingProduct(u2 - u1in2, u2 - u1in2)

            let chiSquare2 = squareDist2 * invSigmaSquare

            if chiSquare2 > th {
                bIn = false
            } else {
                score += th - chiSquare2
            }

            if bIn {
                vbMatchesInliers[i] = true
            } else {
                vbMatchesInliers[i] = false
            }
        }

        return score
    }

    /// TwoViewReconstruction::CheckFundamental
    func CheckFundamental(_ F21: Matrix3f, _ vbMatchesInliers: inout [Bool], _ sigma: Float) -> Float {
        let N = mvMatches12.count

        let f11 = F21[r: 0, c: 0]
        let f12 = F21[r: 0, c: 1]
        let f13 = F21[r: 0, c: 2]
        let f21 = F21[r: 1, c: 0]
        let f22 = F21[r: 1, c: 1]
        let f23 = F21[r: 1, c: 2]
        let f31 = F21[r: 2, c: 0]
        let f32 = F21[r: 2, c: 1]
        let f33 = F21[r: 2, c: 2]

        // vector<bool>::resize(N): new elements false
        if vbMatchesInliers.count > N { vbMatchesInliers.removeLast(vbMatchesInliers.count - N) }
        while vbMatchesInliers.count < N { vbMatchesInliers.append(false) }

        var score: Float = 0

        let th: Float = Float(3.841)
        let thScore: Float = Float(5.991)

        let invSigmaSquare = Float(1.0 / Double(sigma * sigma))

        for i in 0..<N {
            var bIn = true

            let kp1 = mvKeys1[mvMatches12[i].0]
            let kp2 = mvKeys2[mvMatches12[i].1]

            let u1 = kp1.x
            let v1 = kp1.y
            let u2 = kp2.x
            let v2 = kp2.y

            // Reprojection error in second image
            // l2=F21x1=(a2,b2,c2)

            let a2 = (f12 * v1).addingProduct(f11, u1) + f13
            let b2 = (f22 * v1).addingProduct(f21, u1) + f23
            let c2 = (f32 * v1).addingProduct(f31, u1) + f33

            let num2 = (b2 * v2).addingProduct(a2, u2) + c2

            let squareDist1 = num2 * num2 / (b2 * b2).addingProduct(a2, a2)

            let chiSquare1 = squareDist1 * invSigmaSquare

            if chiSquare1 > th {
                bIn = false
            } else {
                score += thScore - chiSquare1
            }

            // Reprojection error in second image
            // l1 =x2tF21=(a1,b1,c1)

            let a1 = (f21 * v2).addingProduct(f11, u2) + f31
            let b1 = (f22 * v2).addingProduct(f12, u2) + f32
            let c1 = (f23 * v2).addingProduct(f13, u2) + f33

            let num1 = (b1 * v1).addingProduct(a1, u1) + c1

            let squareDist2 = num1 * num1 / (b1 * b1).addingProduct(a1, a1)

            let chiSquare2 = squareDist2 * invSigmaSquare

            if chiSquare2 > th {
                bIn = false
            } else {
                score += thScore - chiSquare2
            }

            if bIn {
                vbMatchesInliers[i] = true
            } else {
                vbMatchesInliers[i] = false
            }
        }

        return score
    }

    /// TwoViewReconstruction::ReconstructF
    func ReconstructF(_ vbMatchesInliers: inout [Bool], _ F21: Matrix3f, _ K: Matrix3f, _ T21: inout Sophus.SE3f,
                      _ vP3D: inout [Point3f], _ vbTriangulated: inout [Bool], _ minParallax: Float, _ minTriangulated: Int) -> Bool {
        var N = 0
        for i in 0..<vbMatchesInliers.count where vbMatchesInliers[i] {
            N += 1
        }

        // Compute Essential Matrix from Fundamental Matrix
        let E21 = lieMatMul(twvMul3TN(K, F21), K)

        var R1 = Matrix3f(), R2 = Matrix3f()
        var t = Vector3f(repeating: 0)

        // Recover the 4 motion hypotheses
        DecomposeE(E21, &R1, &R2, &t)

        let t1 = t
        let t2 = -t

        // Reconstruct with the 4 hyphoteses and check
        var vP3D1: [Point3f] = [], vP3D2: [Point3f] = [], vP3D3: [Point3f] = [], vP3D4: [Point3f] = []
        var vbTriangulated1: [Bool] = [], vbTriangulated2: [Bool] = [], vbTriangulated3: [Bool] = [], vbTriangulated4: [Bool] = []
        var parallax1: Float = 0, parallax2: Float = 0, parallax3: Float = 0, parallax4: Float = 0

        let th2 = Float(4.0 * Double(mSigma2))
        let nGood1 = CheckRT(R1, t1, mvKeys1, mvKeys2, mvMatches12, vbMatchesInliers, K, &vP3D1, th2, &vbTriangulated1, &parallax1)
        let nGood2 = CheckRT(R2, t1, mvKeys1, mvKeys2, mvMatches12, vbMatchesInliers, K, &vP3D2, th2, &vbTriangulated2, &parallax2)
        let nGood3 = CheckRT(R1, t2, mvKeys1, mvKeys2, mvMatches12, vbMatchesInliers, K, &vP3D3, th2, &vbTriangulated3, &parallax3)
        let nGood4 = CheckRT(R2, t2, mvKeys1, mvKeys2, mvMatches12, vbMatchesInliers, K, &vP3D4, th2, &vbTriangulated4, &parallax4)

        let maxGood = max(nGood1, max(nGood2, max(nGood3, nGood4)))

        let nMinGood = max(cppInt(0.9 * Double(N)), minTriangulated)

        var nsimilar = 0
        if Double(nGood1) > 0.7 * Double(maxGood) { nsimilar += 1 }
        if Double(nGood2) > 0.7 * Double(maxGood) { nsimilar += 1 }
        if Double(nGood3) > 0.7 * Double(maxGood) { nsimilar += 1 }
        if Double(nGood4) > 0.7 * Double(maxGood) { nsimilar += 1 }

        // If there is not a clear winner or not enough triangulated points reject initialization
        if maxGood < nMinGood || nsimilar > 1 {
            return false
        }

        // If best reconstruction has enough parallax initialize
        if maxGood == nGood1 {
            if parallax1 > minParallax {
                vP3D = vP3D1
                vbTriangulated = vbTriangulated1

                T21 = Sophus.SE3f(R1, t1)
                return true
            }
        } else if maxGood == nGood2 {
            if parallax2 > minParallax {
                vP3D = vP3D2
                vbTriangulated = vbTriangulated2

                T21 = Sophus.SE3f(R2, t1)
                return true
            }
        } else if maxGood == nGood3 {
            if parallax3 > minParallax {
                vP3D = vP3D3
                vbTriangulated = vbTriangulated3

                T21 = Sophus.SE3f(R1, t2)
                return true
            }
        } else if maxGood == nGood4 {
            if parallax4 > minParallax {
                vP3D = vP3D4
                vbTriangulated = vbTriangulated4

                T21 = Sophus.SE3f(R2, t2)
                return true
            }
        }

        return false
    }

    /// TwoViewReconstruction::ReconstructH
    func ReconstructH(_ vbMatchesInliers: inout [Bool], _ H21: Matrix3f, _ K: Matrix3f, _ T21: inout Sophus.SE3f,
                      _ vP3D: inout [Point3f], _ vbTriangulated: inout [Bool], _ minParallax: Float, _ minTriangulated: Int) -> Bool {
        var N = 0
        for i in 0..<vbMatchesInliers.count where vbMatchesInliers[i] {
            N += 1
        }

        // We recover 8 motion hypotheses using the method of Faugeras et al.
        // Motion and structure from motion in a piecewise planar environment.
        // International Journal of Pattern Recognition and Artificial Intelligence, 1988
        let invK = eigenInverse(K)
        let A = lieMatMul(lieMatMul(invK, H21), K)

        let svd = twvJacobiSVD3f(A)
        let U = svd.U
        let V = svd.V
        let Vt = V.transpose
        let w = Vector3f(svd.singularValues[0], svd.singularValues[1], svd.singularValues[2])

        let s = twvDeterminant(U) * twvDeterminant(Vt)

        let d1 = w[0]
        let d2 = w[1]
        let d3 = w[2]

        if Double(d1 / d2) < 1.00001 || Double(d2 / d3) < 1.00001 {
            return false
        }

        var vR: [Matrix3f] = []
        var vt: [Vector3f] = []
        var vn: [Vector3f] = []
        vR.reserveCapacity(8)
        vt.reserveCapacity(8)
        vn.reserveCapacity(8)

        // a*a - b*b as clang contracts it: fma(a, a, -(b*b))
        @inline(__always) func sq2(_ a: Float, _ b: Float) -> Float { (-(b * b)).addingProduct(a, a) }

        //n'=[x1 0 x3] 4 posibilities e1=e3=1, e1=1 e3=-1, e1=-1 e3=1, e1=e3=-1
        let aux1 = (sq2(d1, d2) / sq2(d1, d3)).squareRoot()
        let aux3 = (sq2(d2, d3) / sq2(d1, d3)).squareRoot()
        let x1: [Float] = [aux1, aux1, -aux1, -aux1]
        let x3: [Float] = [aux3, -aux3, aux3, -aux3]

        //case d'=d2
        let aux_stheta = (sq2(d1, d2) * sq2(d2, d3)).squareRoot() / ((d1 + d3) * d2)

        // d2*d2+d1*d3 -> fma(d2, d2, d1*d3)
        let ctheta = (d1 * d3).addingProduct(d2, d2) / ((d1 + d3) * d2)
        let stheta: [Float] = [aux_stheta, -aux_stheta, -aux_stheta, aux_stheta]

        for i in 0..<4 {
            var Rp = Matrix3f()
            Rp[r: 0, c: 0] = ctheta
            Rp[r: 0, c: 2] = -stheta[i]
            Rp[r: 1, c: 1] = 1.0
            Rp[r: 2, c: 0] = stheta[i]
            Rp[r: 2, c: 2] = ctheta

            // s*U*Rp*Vt = ((s*U)*Rp)*Vt
            let R = lieMatMul(lieMatMul(s * U, Rp), Vt)
            vR.append(R)

            var tp = Vector3f(repeating: 0)
            tp[0] = x1[i]
            tp[1] = 0
            tp[2] = -x3[i]
            tp *= d1 - d3

            let t = lieMatMul(U, tp)
            vt.append(t / eigenNorm(t))

            var np = Vector3f(repeating: 0)
            np[0] = x1[i]
            np[1] = 0
            np[2] = x3[i]

            var n = lieMatMul(V, np)
            if n[2] < 0 {
                n = -n
            }
            vn.append(n)
        }

        //case d'=-d2
        let aux_sphi = (sq2(d1, d2) * sq2(d2, d3)).squareRoot() / ((d1 - d3) * d2)

        // d1*d3-d2*d2 -> fma(d1, d3, -(d2*d2))
        let cphi = (-(d2 * d2)).addingProduct(d1, d3) / ((d1 - d3) * d2)
        let sphi: [Float] = [aux_sphi, -aux_sphi, -aux_sphi, aux_sphi]

        for i in 0..<4 {
            var Rp = Matrix3f()
            Rp[r: 0, c: 0] = cphi
            Rp[r: 0, c: 2] = sphi[i]
            Rp[r: 1, c: 1] = -1
            Rp[r: 2, c: 0] = sphi[i]
            Rp[r: 2, c: 2] = -cphi

            let R = lieMatMul(lieMatMul(s * U, Rp), Vt)
            vR.append(R)

            var tp = Vector3f(repeating: 0)
            tp[0] = x1[i]
            tp[1] = 0
            tp[2] = x3[i]
            tp *= d1 + d3

            let t = lieMatMul(U, tp)
            vt.append(t / eigenNorm(t))

            var np = Vector3f(repeating: 0)
            np[0] = x1[i]
            np[1] = 0
            np[2] = x3[i]

            var n = lieMatMul(V, np)
            if n[2] < 0 {
                n = -n
            }
            vn.append(n)
        }

        var bestGood = 0
        var secondBestGood = 0
        var bestSolutionIdx = -1
        var bestParallax: Float = -1
        var bestP3D: [Point3f] = []
        var bestTriangulated: [Bool] = []

        // Instead of applying the visibility constraints proposed in the Faugeras' paper (which could fail for points seen with low parallax)
        // We reconstruct all hypotheses and check in terms of triangulated points and parallax
        let th2 = Float(4.0 * Double(mSigma2))
        for i in 0..<8 {
            var parallaxi: Float = 0
            var vP3Di: [Point3f] = []
            var vbTriangulatedi: [Bool] = []
            let nGood = CheckRT(vR[i], vt[i], mvKeys1, mvKeys2, mvMatches12, vbMatchesInliers, K, &vP3Di, th2, &vbTriangulatedi, &parallaxi)

            if nGood > bestGood {
                secondBestGood = bestGood
                bestGood = nGood
                bestSolutionIdx = i
                bestParallax = parallaxi
                bestP3D = vP3Di
                bestTriangulated = vbTriangulatedi
            } else if nGood > secondBestGood {
                secondBestGood = nGood
            }
        }

        if Double(secondBestGood) < 0.75 * Double(bestGood) && bestParallax >= minParallax && bestGood > minTriangulated
            && Double(bestGood) > 0.9 * Double(N) {
            T21 = Sophus.SE3f(vR[bestSolutionIdx], vt[bestSolutionIdx])
            vbTriangulated = bestTriangulated
            // (the C++ computes bestP3D but never assigns vP3D)
            _ = bestP3D

            return true
        }

        return false
    }

    /// TwoViewReconstruction::Normalize
    func Normalize(_ vKeys: [ORBKeyPoint], _ vNormalizedPoints: inout [Point2f], _ T: inout Matrix3f) {
        var meanX: Float = 0
        var meanY: Float = 0
        let N = vKeys.count

        vNormalizedPoints = [Point2f](repeating: Point2f(0, 0), count: N)

        for i in 0..<N {
            meanX += vKeys[i].x
            meanY += vKeys[i].y
        }

        meanX = meanX / Float(N)
        meanY = meanY / Float(N)

        var meanDevX: Float = 0
        var meanDevY: Float = 0

        for i in 0..<N {
            vNormalizedPoints[i].x = vKeys[i].x - meanX
            vNormalizedPoints[i].y = vKeys[i].y - meanY

            meanDevX += abs(vNormalizedPoints[i].x)
            meanDevY += abs(vNormalizedPoints[i].y)
        }

        meanDevX = meanDevX / Float(N)
        meanDevY = meanDevY / Float(N)

        let sX = Float(1.0 / Double(meanDevX))
        let sY = Float(1.0 / Double(meanDevY))

        for i in 0..<N {
            vNormalizedPoints[i].x = vNormalizedPoints[i].x * sX
            vNormalizedPoints[i].y = vNormalizedPoints[i].y * sY
        }

        T = Matrix3f()
        T[r: 0, c: 0] = sX
        T[r: 1, c: 1] = sY
        T[r: 0, c: 2] = -meanX * sX
        T[r: 1, c: 2] = -meanY * sY
        T[r: 2, c: 2] = 1.0
    }

    /// TwoViewReconstruction::CheckRT
    func CheckRT(_ R: Matrix3f, _ t: Vector3f, _ vKeys1: [ORBKeyPoint], _ vKeys2: [ORBKeyPoint], _ vMatches12: [Match],
                 _ vbMatchesInliers: [Bool], _ K: Matrix3f, _ vP3D: inout [Point3f], _ th2: Float, _ vbGood: inout [Bool],
                 _ parallax: inout Float) -> Int {
        // Calibration parameters
        let fx = K[r: 0, c: 0]
        let fy = K[r: 1, c: 1]
        let cx = K[r: 0, c: 2]
        let cy = K[r: 1, c: 2]

        vbGood = [Bool](repeating: false, count: vKeys1.count)
        vP3D = [Point3f](repeating: Point3f(0, 0, 0), count: vKeys1.count)

        var vCosParallax: [Float] = []
        vCosParallax.reserveCapacity(vKeys1.count)

        // Camera 1 Projection Matrix K[I|0]
        var P1 = Matrix34f()
        P1[0] = K[0]
        P1[1] = K[1]
        P1[2] = K[2]

        let O1 = Vector3f(repeating: 0)

        // Camera 2 Projection Matrix K[R|t]
        var P2 = Matrix34f()
        // P2 = K * [R|t]: column by column, as the 3x3 kernel
        P2[0] = lieMatMul(K, R[0])
        P2[1] = lieMatMul(K, R[1])
        P2[2] = lieMatMul(K, R[2])
        P2[3] = lieMatMul(K, t)

        // -R.transpose() * t: the row-major left operand sums (p0 + p1) + p2
        let O2 = -twvMul3TNVec(R, t)

        var nGood = 0

        for i in 0..<vMatches12.count {
            if !vbMatchesInliers[i] { continue }

            let kp1 = vKeys1[vMatches12[i].0]
            let kp2 = vKeys2[vMatches12[i].1]

            var p3dC1 = Vector3f(repeating: Float.nan)
            let x_p1 = Vector3f(kp1.x, kp1.y, 1)
            let x_p2 = Vector3f(kp2.x, kp2.y, 1)

            _ = GeometricTools.Triangulate(x_p1, x_p2, P1, P2, &p3dC1)

            if !p3dC1[0].isFinite || !p3dC1[1].isFinite || !p3dC1[2].isFinite {
                vbGood[vMatches12[i].0] = false
                continue
            }

            // Check parallax
            let normal1 = p3dC1 - O1
            let dist1 = eigenNorm(normal1)

            let normal2 = p3dC1 - O2
            let dist2 = eigenNorm(normal2)

            let cosParallax = eigenDot(normal1, normal2) / (dist1 * dist2)

            // Check depth in front of first camera (only if enough parallax, as "infinite" points can easily go to negative depth)
            if p3dC1[2] <= 0 && Double(cosParallax) < 0.99998 { continue }

            // Check depth in front of second camera (only if enough parallax, as "infinite" points can easily go to negative depth)
            let p3dC2 = lieMatMul(R, p3dC1) + t

            if p3dC2[2] <= 0 && Double(cosParallax) < 0.99998 { continue }

            // Check reprojection error in first image
            let invZ1 = Float(1.0 / Double(p3dC1[2]))
            // fx*x*invZ1+cx -> fma(fx*x, invZ1, cx)
            let im1x = cx.addingProduct(fx * p3dC1[0], invZ1)
            let im1y = cy.addingProduct(fy * p3dC1[1], invZ1)

            let squareError1 = ((im1y - kp1.y) * (im1y - kp1.y)).addingProduct(im1x - kp1.x, im1x - kp1.x)

            if squareError1 > th2 { continue }

            // Check reprojection error in second image
            let invZ2 = Float(1.0 / Double(p3dC2[2]))
            let im2x = cx.addingProduct(fx * p3dC2[0], invZ2)
            let im2y = cy.addingProduct(fy * p3dC2[1], invZ2)

            let squareError2 = ((im2y - kp2.y) * (im2y - kp2.y)).addingProduct(im2x - kp2.x, im2x - kp2.x)

            if squareError2 > th2 { continue }

            vCosParallax.append(cosParallax)
            vP3D[vMatches12[i].0] = Point3f(p3dC1[0], p3dC1[1], p3dC1[2])
            nGood += 1

            if Double(cosParallax) < 0.99998 {
                vbGood[vMatches12[i].0] = true
            }
        }

        if nGood > 0 {
            vCosParallax.sort()

            let idx = min(50, vCosParallax.count - 1)
            // acos(float) * 180 (float), / CV_PI (double), stored in a float
            parallax = Float(Double(acos(vCosParallax[idx]) * 180) / Double.pi)
        } else {
            parallax = 0
        }

        return nGood
    }

    /// TwoViewReconstruction::DecomposeE
    func DecomposeE(_ E: Matrix3f, _ R1: inout Matrix3f, _ R2: inout Matrix3f, _ t: inout Vector3f) {
        let svd = twvJacobiSVD3f(E)

        let U = svd.U
        let Vt = svd.V.transpose

        t = U[2]
        t = t / eigenNorm(t)

        var W = Matrix3f()
        W[r: 0, c: 1] = -1
        W[r: 1, c: 0] = 1
        W[r: 2, c: 2] = 1

        R1 = lieMatMul(lieMatMul(U, W), Vt)
        if twvDeterminant(R1) < 0 {
            R1 = -R1
        }

        R2 = lieMatMul(lieMatMul(U, W.transpose), Vt)
        if twvDeterminant(R2) < 0 {
            R2 = -R2
        }
    }
}

/// Eigen's A^T * B for 3x3 float (a transposed left operand is row-major: each coefficient is
/// the linear redux (p0 + p1) + p2 without FMA).
private func twvMul3TN(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    var C = Matrix3f()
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

/// Eigen's A^T * v for 3x3 float, same evaluation as twvMul3TN.
private func twvMul3TNVec(_ A: Matrix3f, _ v: Vector3f) -> Vector3f {
    var r = Vector3f(repeating: 0)
    for i in 0..<3 {
        let p0 = A[r: 0, c: i] * v[0]
        let p1 = A[r: 1, c: i] * v[1]
        let p2 = A[r: 2, c: i] * v[2]
        r[i] = (p0 + p1) + p2
    }
    return r
}

/// Eigen's Matrix3f::determinant() (Eigen 3.4.0 LU/Determinant.h, determinant_impl<3>): the expansion
/// along row 0, h(a, b, c) = m(0,a) * (m(1,b)*m(2,c) - m(1,c)*m(2,b)) with the 2x2 minor contracted
/// to fma(m(1,b), m(2,c), -(m(1,c)*m(2,b))), and (h(0,1,2) - h(1,0,2)) + h(2,0,1) not contracted
/// (the helper is a separate function). Checked bit for bit on 40000 matrices.
private func twvDeterminant(_ m: Matrix3f) -> Float {
    func h(_ a: Int, _ b: Int, _ c: Int) -> Float {
        m[r: 0, c: a] * (-(m[r: 1, c: c] * m[r: 2, c: b])).addingProduct(m[r: 1, c: b], m[r: 2, c: c])
    }
    return (h(0, 1, 2) - h(1, 0, 2)) + h(2, 0, 1)
}

// MARK: - Eigen::JacobiSVD (bit-exact port, shared with MLPnPsolver.swift)

/// Eigen::JacobiSVD<Eigen::Matrix3f>(M, ComputeFullU | ComputeFullV): U, V and the singular values.
private func twvJacobiSVD3f(_ M: Matrix3f) -> (U: Matrix3f, V: Matrix3f, singularValues: [Float]) {
    var a = [Float](repeating: 0, count: 9)
    for c in 0..<3 { for r in 0..<3 { a[c * 3 + r] = M[r: r, c: c] } }
    let svd = eigenJacobiSVD(a, 3, 3, computeU: true)
    var U = Matrix3f(), V = Matrix3f()
    for c in 0..<3 { for r in 0..<3 { U[r: r, c: c] = svd.u(r, c); V[r: r, c: c] = svd.v(r, c) } }
    return (U, V, svd.singularValues)
}

/// Result of eigenJacobiSVD: Eigen's singularValues(), matrixU() (rows x rows, empty unless
/// requested) and matrixV() (cols x cols), column-major.
struct EigenJacobiSVDResult<T: BinaryFloatingPoint> {
    var singularValues: [T]
    var U: [T]
    var V: [T]
    let rows: Int
    let cols: Int
    /// matrixU()(r, c)
    func u(_ r: Int, _ c: Int) -> T { U[c * rows + r] }
    /// matrixV()(r, c)
    func v(_ r: Int, _ c: Int) -> T { V[c * cols + r] }
}

/// Eigen::JacobiRotation<T> (Jacobi.h)
private struct EigenJacobiRotation<T: BinaryFloatingPoint> {
    var c: T
    var s: T
    /// transpose()
    func transpose() -> EigenJacobiRotation { EigenJacobiRotation(c: c, s: -s) }
    /// operator*: m_c * o.m_c - m_s * o.m_s and m_c * o.m_s + m_s * o.m_c, contracted by clang to
    /// fma(c, oc, -(s * os)) and fma(c, os, s * oc)
    func mul(_ o: EigenJacobiRotation) -> EigenJacobiRotation {
        EigenJacobiRotation(c: (-(s * o.s)).addingProduct(c, o.c), s: (s * o.c).addingProduct(c, o.s))
    }
    /// makeJacobi(x, y, z) for real scalars
    static func makeJacobi(_ x: T, _ y: T, _ z: T) -> EigenJacobiRotation {
        let deno = 2 * abs(y)
        if deno < T.leastNormalMagnitude {
            return EigenJacobiRotation(c: 1, s: 0)
        }
        let tau = (x - z) / deno
        let w = (tau * tau + 1).squareRoot()   // sqrt(abs2(tau) + 1): abs2 is a call, not contracted
        let t: T = tau > 0 ? 1 / (tau + w) : 1 / (tau - w)
        let sign_t: T = t > 0 ? 1 : -1
        let n = 1 / (t * t + 1).squareRoot()
        return EigenJacobiRotation(c: n, s: -sign_t * (y / abs(y)) * abs(t) * n)
    }
}

/// apply_rotation_in_the_plane, element by element: *x = c*xi + s*yi; *y = -s*xi + c*yi, contracted
/// by clang to fma(c, xi, s*yi) and fma(-s, xi, c*yi) (the scalar path of Jacobi.h). Measured against
/// the library's compiled JacobiSVD<MatrixXf>::compute: every element of a rotated row or column,
/// including the 16-byte aligned middle part of a contiguous dynamic column that Jacobi.h hands to
/// its packet path (pmul / padd / psub), comes out as these two fmas (the unfused packet arithmetic
/// differs in every case with n >= 4), so the alignment split does not have to be reproduced.
@inline(__always) private func eigenRotScalar<T: BinaryFloatingPoint>(_ x: inout T, _ y: inout T, _ c: T, _ s: T) {
    let xi = x, yi = y
    x = (s * yi).addingProduct(c, xi)
    y = (c * yi).addingProduct(-s, xi)
}

/// Rotation of two rows p, q of a column-major n x m matrix (applyOnTheLeft(p, q, j)): strided, scalar.
private func eigenRotateRows<T: BinaryFloatingPoint>(_ a: inout [T], _ ld: Int, _ ncols: Int, _ p: Int, _ q: Int,
                                                    _ j: EigenJacobiRotation<T>) {
    if j.c == 1 && j.s == 0 { return }
    for i in 0..<ncols {
        var x = a[i * ld + p], y = a[i * ld + q]
        eigenRotScalar(&x, &y, j.c, j.s)
        a[i * ld + p] = x; a[i * ld + q] = y
    }
}

/// Rotation of two columns p, q (length ld) of a column-major dynamic matrix with rotation j
/// (applyOnTheRight(p, q, r) passes j = r.transpose()); see eigenRotScalar for why the packet part
/// of Eigen's loop needs no separate treatment.
private func eigenRotateCols<T: BinaryFloatingPoint>(_ a: inout [T], _ ld: Int, _ p: Int, _ q: Int,
                                                    _ j: EigenJacobiRotation<T>) {
    if j.c == 1 && j.s == 0 { return }
    for i in 0..<ld {
        var x = a[p * ld + i], y = a[q * ld + i]
        eigenRotScalar(&x, &y, j.c, j.s)
        a[p * ld + i] = x; a[q * ld + i] = y
    }
}

/// Sum of a[i] * b[i] (or squaredNorm with a == b) as Eigen's redux_impl<LinearVectorizedTraversal,
/// NoUnrolling> (Redux.h) evaluates it on an expression without direct access (alignedStart 0):
/// two packet accumulators (pmul / padd, no fma), predux ((l0 + l2) + (l1 + l3) for Packet4f,
/// l0 + l1 for Packet2d), then the scalar tail; fewer than one packet: a plain left-to-right sum.
private func eigenReduxDot<T: BinaryFloatingPoint>(_ n: Int, _ a: UnsafePointer<T>, _ b: UnsafePointer<T>) -> T {
    if n == 0 { return 0 }
    let P = T.self == Float.self ? 4 : 2
    let alignedSize = (n / P) * P
    let alignedSize2 = (n / (2 * P)) * (2 * P)
    if alignedSize == 0 {
        var res = a[0] * b[0]
        var i = 1
        while i < n { res = res + a[i] * b[i]; i += 1 }
        return res
    }
    var p0: [T] = (0..<P).map { a[$0] * b[$0] }
    if alignedSize > P {
        var p1: [T] = (0..<P).map { a[P + $0] * b[P + $0] }
        var index = 2 * P
        while index < alignedSize2 {
            for l in 0..<P {
                p0[l] = p0[l] + a[index + l] * b[index + l]
                p1[l] = p1[l] + a[index + P + l] * b[index + P + l]
            }
            index += 2 * P
        }
        for l in 0..<P { p0[l] = p0[l] + p1[l] }
        if alignedSize > alignedSize2 {
            for l in 0..<P { p0[l] = p0[l] + a[alignedSize2 + l] * b[alignedSize2 + l] }
        }
    }
    var res: T = P == 4 ? (p0[0] + p0[2]) + (p0[1] + p0[3]) : p0[0] + p0[1]
    var i = alignedSize
    while i < n { res = res + a[i] * b[i]; i += 1 }
    return res
}

/// general_matrix_vector_product<RowMajor>::run (GeneralMatrixVector.h) with res = 0 and alpha = 1:
/// res[r] = sum_j lhs[r * lhsStride + j] * x[j]. Rows in groups of 8, 4, 2 (n8 = 0 for strides above
/// 32000 bytes) and single rows: P lanes of fma over the full packets, predux, for a single trailing
/// row of floats also a Packet2f half packet (fma), then the scalar tail c += a * x (not fused), and
/// res = fma(alpha, c, res).
private func eigenGemvRowMajor<T: BinaryFloatingPoint>(_ rows: Int, _ cols: Int, _ lhs: UnsafePointer<T>,
                                                      _ lhsStride: Int, _ x: UnsafePointer<T>,
                                                      _ res: UnsafeMutablePointer<T>) {
    let isFloat = T.self == Float.self
    let P = isFloat ? 4 : 2
    let n8 = lhsStride * MemoryLayout<T>.size > 32000 ? 0 : rows - 7
    let n4 = rows - 3, n2 = rows - 1
    var i = 0
    while i < n8 { i += 8 }
    while i < n4 { i += 4 }
    while i < n2 { i += 2 }
    let firstSingle = i
    for r in 0..<rows {
        let row = lhs + r * lhsStride
        var l: [T] = [0, 0, 0, 0]
        var j = 0
        while j + P <= cols {
            for k in 0..<P { l[k] = l[k].addingProduct(row[j + k], x[j + k]) }
            j += P
        }
        var cc: T = isFloat ? (l[0] + l[2]) + (l[1] + l[3]) : l[0] + l[1]
        if isFloat && r >= firstSingle {
            var h0: T = 0, h1: T = 0
            while j + 2 <= cols {
                h0 = h0.addingProduct(row[j], x[j]); h1 = h1.addingProduct(row[j + 1], x[j + 1])
                j += 2
            }
            cc = cc + (h0 + h1)
        }
        while j < cols { cc = cc + row[j] * x[j]; j += 1 }
        res[r] = res[r].addingProduct(1, cc)
    }
}

/// MatrixBase::applyHouseholderOnTheLeft(essential, tau, workspace) on the nr x nc block of `a`
/// (column-major, leading dimension ld) starting at (r0, c0); the essential part (length nr - 1) is
/// ess[essOff ..< essOff + nr - 1]. tmp = essential^T * bottom (row-major GEMV of bottom^T, or the
/// inner-product fallback of generic_product_impl<GemvProduct> for a single column), tmp += row(0),
/// row(0) -= tau * tmp, bottom -= (tau * essential) * tmp (outer product, column by column); none of
/// these is contracted.
private func eigenApplyHouseholderOnTheLeft<T: BinaryFloatingPoint>(_ a: inout [T], _ ld: Int, _ r0: Int, _ c0: Int,
                                                                   _ nr: Int, _ nc: Int,
                                                                   _ ess: [T], _ essOff: Int, _ tau: T) {
    if nc == 0 { return }
    if nr == 1 {
        let f = 1 - tau
        for j in 0..<nc { a[(c0 + j) * ld + r0] = a[(c0 + j) * ld + r0] * f }
        return
    }
    if tau == 0 { return }
    var tmp = [T](repeating: 0, count: nc)
    let m = nr - 1
    ess.withUnsafeBufferPointer { e in
        a.withUnsafeBufferPointer { ap in
            let bottom = ap.baseAddress! + (c0 * ld + r0 + 1)
            if nc == 1 {
                // dst.coeffRef(0,0) += alpha * lhs.row(0).dot(rhs.col(0))
                tmp[0] = tmp[0].addingProduct(1, eigenReduxDot(m, e.baseAddress! + essOff, bottom))
            } else {
                tmp.withUnsafeMutableBufferPointer { tp in
                    eigenGemvRowMajor(nc, m, bottom, ld, e.baseAddress! + essOff, tp.baseAddress!)
                }
            }
        }
    }
    for j in 0..<nc { tmp[j] = tmp[j] + a[(c0 + j) * ld + r0] }
    for j in 0..<nc { a[(c0 + j) * ld + r0] = a[(c0 + j) * ld + r0] - tau * tmp[j] }
    var te = [T](repeating: 0, count: m)
    for i in 0..<m { te[i] = tau * ess[essOff + i] }
    for j in 0..<nc {
        let base = (c0 + j) * ld + r0 + 1
        for i in 0..<m { a[base + i] = a[base + i] - tmp[j] * te[i] }
    }
}

/// ColPivHouseholderQR::computeInPlace (ColPivHouseholderQR.h) on the rows x cols column-major `a`:
/// returns the Householder coefficients and the column permutation indices (colsPermutation()).
private func eigenColPivHouseholderQR<T: BinaryFloatingPoint>(_ a: inout [T], _ rows: Int, _ cols: Int)
    -> (hCoeffs: [T], perm: [Int]) {
    let ld = rows
    let size = min(rows, cols)
    var hCoeffs = [T](repeating: 0, count: size)
    var colNormsUpdated = [T](repeating: 0, count: cols)
    var colNormsDirect = [T](repeating: 0, count: cols)
    a.withUnsafeBufferPointer { ap in
        for k in 0..<cols {
            let c = ap.baseAddress! + k * ld
            colNormsDirect[k] = eigenReduxDot(rows, c, c).squareRoot()
            colNormsUpdated[k] = colNormsDirect[k]
        }
    }
    let normDowndateThreshold = T.ulpOfOne.squareRoot()
    var transpositions = [Int](repeating: 0, count: cols)

    for k in 0..<size {
        // m_colNormsUpdated.tail(cols-k).maxCoeff(&biggest_col_index): first maximum
        var best = colNormsUpdated[k], biggest = 0
        for i in 1..<max(1, cols - k) where colNormsUpdated[k + i] > best {
            best = colNormsUpdated[k + i]; biggest = i
        }
        biggest += k
        transpositions[k] = biggest
        if k != biggest {
            for r in 0..<rows { a.swapAt(k * ld + r, biggest * ld + r) }
            colNormsUpdated.swapAt(k, biggest)
            colNormsDirect.swapAt(k, biggest)
        }

        // m_qr.col(k).tail(rows-k).makeHouseholderInPlace(m_hCoeffs.coeffRef(k), beta)
        let c0 = a[k * ld + k]
        let tailLen = rows - k - 1
        let tailSqNorm: T = tailLen == 0 ? 0 : a.withUnsafeBufferPointer { ap in
            eigenReduxDot(tailLen, ap.baseAddress! + (k * ld + k + 1), ap.baseAddress! + (k * ld + k + 1))
        }
        var tau: T
        var beta: T
        if tailSqNorm <= T.leastNormalMagnitude {
            tau = 0
            beta = c0
            for i in 0..<tailLen { a[k * ld + k + 1 + i] = 0 }
        } else {
            beta = (c0 * c0 + tailSqNorm).squareRoot()
            if c0 >= 0 { beta = -beta }
            let den = c0 - beta
            for i in 0..<tailLen { a[k * ld + k + 1 + i] = a[k * ld + k + 1 + i] / den }
            tau = (beta - c0) / beta
        }
        hCoeffs[k] = tau
        a[k * ld + k] = beta

        // m_qr.bottomRightCorner(rows-k, cols-k-1).applyHouseholderOnTheLeft(m_qr.col(k).tail(rows-k-1), ...)
        let ess = a
        eigenApplyHouseholderOnTheLeft(&a, ld, k, k + 1, rows - k, cols - k - 1, ess, k * ld + k + 1, tau)

        // update the column norms (LAPACK xGEQPF downdate)
        if k + 1 < cols {
            for j in (k + 1)..<cols where colNormsUpdated[j] != 0 {
                var temp = abs(a[j * ld + k]) / colNormsUpdated[j]
                temp = (1 + temp) * (1 - temp)
                temp = temp < 0 ? 0 : temp
                let q = colNormsUpdated[j] / colNormsDirect[j]
                let temp2 = temp * (q * q)
                if temp2 <= normDowndateThreshold {
                    let n = rows - k - 1
                    colNormsDirect[j] = n == 0 ? 0 : a.withUnsafeBufferPointer { ap in
                        eigenReduxDot(n, ap.baseAddress! + (j * ld + k + 1), ap.baseAddress! + (j * ld + k + 1))
                    }.squareRoot()
                    colNormsUpdated[j] = colNormsDirect[j]
                } else {
                    colNormsUpdated[j] = colNormsUpdated[j] * temp.squareRoot()
                }
            }
        }
    }

    var perm = Array(0..<cols)
    for k in 0..<size { perm.swapAt(k, transpositions[k]) }
    return (hCoeffs, perm)
}

/// HouseholderSequence::evalTo (dst = householderQ(), n x n, unblocked branch): dst = I, then for
/// k = len-1 ... 0 the bottom-right (n-k) x (n-k) corner gets applyHouseholderOnTheLeft with the
/// essential part qr.col(k).tail(n-k-1) and hCoeffs[k].
private func eigenHouseholderQ<T: BinaryFloatingPoint>(_ qr: [T], _ n: Int, _ hCoeffs: [T]) -> [T] {
    var dst = [T](repeating: 0, count: n * n)
    for i in 0..<n { dst[i * n + i] = 1 }
    var k = hCoeffs.count - 1
    while k >= 0 {
        eigenApplyHouseholderOnTheLeft(&dst, n, k, k, n - k, n - k, qr, k * n + k + 1, hCoeffs[k])
        k -= 1
    }
    return dst
}

/// Eigen::JacobiSVD<Matrix<T, Dynamic, Dynamic>> (default ColPivHouseholderQRPreconditioner) with
/// ComputeFullV (and ComputeFullU if computeU), JacobiSVD.h of Eigen 3.4.0, operation by operation:
/// scaling by the largest |entry|, the R-SVD step for non-square matrices (ColPivHouseholderQR of A
/// or of A^T), the two-sided Jacobi sweeps (real_2x2_jacobi_svd, rotations of the work matrix rows
/// and of the columns of the work matrix, U and V with the packet / scalar split of
/// apply_rotation_in_the_plane), the sign fix and the selection sort of the singular values.
/// The same code gives JacobiSVD<Matrix3f> bit-exactly: for 3-vectors every rotation takes the
/// scalar path, as the fixed-size 3x3 matrices do.
/// A is column-major rows x cols. A non-finite input (InvalidInput in Eigen) returns zeros / I.
func eigenJacobiSVD<T: BinaryFloatingPoint>(_ A: [T], _ rows: Int, _ cols: Int, computeU: Bool) -> EigenJacobiSVDResult<T> {
    let diagSize = min(rows, cols)
    let precision = 2 * T.ulpOfOne
    let considerAsZero = T.leastNormalMagnitude

    // RealScalar scale = matrix.cwiseAbs().template maxCoeff<PropagateNaN>()
    var scale: T = abs(A[0])
    for i in 1..<A.count {
        let v = abs(A[i])
        if v.isNaN || v > scale { if !scale.isNaN { scale = v } }
    }
    var U: [T] = []
    var V = [T](repeating: 0, count: cols * cols)
    for i in 0..<cols { V[i * cols + i] = 1 }
    if computeU {
        U = [T](repeating: 0, count: rows * rows)
        for i in 0..<rows { U[i * rows + i] = 1 }
    }
    if !scale.isFinite {
        return EigenJacobiSVDResult(singularValues: [T](repeating: 0, count: diagSize), U: U, V: V, rows: rows, cols: cols)
    }
    if scale == 0 { scale = 1 }

    // step 1: the R-SVD step
    var W = [T](repeating: 0, count: diagSize * diagSize)
    let n = diagSize
    if rows != cols {
        let scaled = A.map { $0 / scale }
        if rows > cols {
            var qr = scaled
            let (h, perm) = eigenColPivHouseholderQR(&qr, rows, cols)
            for c in 0..<cols { for r in 0...c { W[c * n + r] = qr[c * rows + r] } }
            if computeU { U = eigenHouseholderQ(qr, rows, h) }
            V = [T](repeating: 0, count: cols * cols)
            for i in 0..<cols { V[i * cols + perm[i]] = 1 }
        } else {
            var adj = [T](repeating: 0, count: cols * rows)   // cols x rows
            for r in 0..<rows { for c in 0..<cols { adj[r * cols + c] = scaled[c * rows + r] } }
            let (h, perm) = eigenColPivHouseholderQR(&adj, cols, rows)
            // m_workMatrix = R.triangularView<Upper>().adjoint()
            for c in 0..<rows { for r in 0...c { W[r * n + c] = adj[c * cols + r] } }
            V = eigenHouseholderQ(adj, cols, h)
            if computeU {
                U = [T](repeating: 0, count: rows * rows)
                for i in 0..<rows { U[i * rows + perm[i]] = 1 }
            }
        }
    } else {
        for i in 0..<(n * n) { W[i] = A[i] / scale }
    }

    // step 2: the Jacobi sweeps
    var maxDiagEntry = abs(W[0])
    for i in 1..<n { let d = abs(W[i * n + i]); maxDiagEntry = maxDiagEntry < d ? d : maxDiagEntry }
    var finished = false
    while !finished {
        finished = true
        for p in 1..<max(1, n) {
            for q in 0..<p {
                let pt = precision * maxDiagEntry
                let threshold = considerAsZero < pt ? pt : considerAsZero
                if abs(W[q * n + p]) > threshold || abs(W[p * n + q]) > threshold {
                    finished = false
                    // real_2x2_jacobi_svd(m_workMatrix, p, q, &j_left, &j_right)
                    var m00 = W[p * n + p], m01 = W[q * n + p], m10 = W[p * n + q], m11 = W[q * n + q]
                    var rot1 = EigenJacobiRotation<T>(c: 1, s: 0)
                    let t = m00 + m11
                    let d = m10 - m01
                    if abs(d) < T.leastNormalMagnitude {
                        rot1.s = 0
                        rot1.c = 1
                    } else {
                        let u = t / d
                        let tmp = (1 + u * u).squareRoot()
                        rot1.s = 1 / tmp
                        rot1.c = u / tmp
                    }
                    if !(rot1.c == 1 && rot1.s == 0) {
                        eigenRotScalar(&m00, &m10, rot1.c, rot1.s)
                        eigenRotScalar(&m01, &m11, rot1.c, rot1.s)
                    }
                    let j_right = EigenJacobiRotation<T>.makeJacobi(m00, m01, m11)
                    let j_left = rot1.mul(j_right.transpose())

                    eigenRotateRows(&W, n, n, p, q, j_left)
                    if computeU { eigenRotateCols(&U, rows, p, q, j_left) }
                    let jr = j_right.transpose()
                    eigenRotateCols(&W, n, p, q, jr)
                    eigenRotateCols(&V, cols, p, q, jr)

                    let a = abs(W[p * n + p]), b = abs(W[q * n + q])
                    let mab = a < b ? b : a
                    maxDiagEntry = maxDiagEntry < mab ? mab : maxDiagEntry
                }
            }
        }
    }

    // step 3: positive singular values
    var sv = [T](repeating: 0, count: n)
    for i in 0..<n {
        let a = W[i * n + i]
        sv[i] = abs(a)
        if computeU && a < 0 {
            for r in 0..<rows { U[i * rows + r] = -U[i * rows + r] }
        }
    }
    for i in 0..<n { sv[i] = sv[i] * scale }

    // step 4: sort in descending order
    for i in 0..<n {
        var pos = 0
        var maxRemaining = sv[i]
        for k in 1..<max(1, n - i) where sv[i + k] > maxRemaining {
            maxRemaining = sv[i + k]
            pos = k
        }
        if maxRemaining == 0 { break }
        if pos != 0 {
            pos += i
            sv.swapAt(i, pos)
            if computeU { for r in 0..<rows { U.swapAt(pos * rows + r, i * rows + r) } }
            for r in 0..<cols { V.swapAt(pos * cols + r, i * cols + r) }
        }
    }
    return EigenJacobiSVDResult(singularValues: sv, U: U, V: V, rows: rows, cols: cols)
}
