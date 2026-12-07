//
//  probe_assembly.cpp  (scripts/oss_check/optimizer-visual)
//  phonevio: measures how Eigen 3.4 (clang -O3, arm64) evaluates g2o's quadratic-form assembly with the
//  fixed sizes ORB-SLAM3 uses, so that G2oOptimizer.swift can follow it bit for bit:
//    BaseUnaryEdge::constructQuadraticForm   b -= rho1 * A^T * Omega * e ;  H += A^T * W * A
//    BaseBinaryEdge::constructQuadraticForm  (vertex "to" free)  b += B^T * omega_r ;  H += B^T * W * B
//  with A, B: 2 x N (N = 6: SE3 pose, 7: Sim3, 3: point), Omega diagonal 2 x 2, W = rho1 * Omega.
//  Each Eigen result is compared with three scalar candidates computed with -ffp-contract=off:
//    plain   every inner product of length 2 as  a0*b0 + a1*b1
//    fma     every inner product as  fma(a1, b1, a0*b0)
//    oddrow  fma for the rows that Eigen handles as 2-wide packets, plain for the last row when N is odd
//  Result (measured 2026-12): the unary H, b and the binary H follow "oddrow"; the binary b (B^T omega_r)
//  is "plain"; omega_r = -Omega e with a diagonal Omega is exact either way. G2oOptimizer.swift sums
//  plainly, which explains the last-bit differences of PoseOptimization / OptimizeSim3 that ov_check
//  reports; with the "oddrow" rule in its unary branch and in the binary diagonal blocks, every
//  PoseOptimization and OptimizeSim3 case of ov_check is bit-identical.
//
//  Build and run (no ORB-SLAM3 library needed):
//    xcrun --sdk macosx clang++ -arch arm64 -std=c++14 -O3 -DNDEBUG -ffp-contract=off \
//      -I$HOME/.orbslam3-upstream/upstream/eigen-3.4.0 probe_assembly.cpp -o probe_assembly && ./probe_assembly
//  -ffp-contract=off keeps the candidates exactly as written; Eigen's own FMAs come from its NEON packet
//  functions (pmadd = vfmaq_f64), which the flag does not change. Counts are mismatching samples of 20000.
//
//  This file is part of the verification of a translation of ORB-SLAM3 (GPLv3 or later).
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Eigen: MPL2.
//
#include <Eigen/Core>
#include <cstdio>
#include <cmath>
#include <random>
using namespace Eigen;

template <int N>
__attribute__((noinline)) void unaryEigen(bool robust, const Matrix<double, 2, N>& A, const Matrix2d& O, const Vector2d& e,
                                          double rho1, Map<Matrix<double, N, N>>& H, Map<Matrix<double, N, 1>>& b) {
    if (robust) {
        Matrix2d W = rho1 * O;
        b.noalias() -= rho1 * A.transpose() * O * e;
        H.noalias() += A.transpose() * W * A;
    } else {
        b.noalias() -= A.transpose() * O * e;
        H.noalias() += A.transpose() * O * A;
    }
}

template <int N>
__attribute__((noinline)) void binaryEigen(bool robust, const Matrix<double, 2, N>& B, const Matrix2d& O, const Vector2d& e,
                                           double rho1, Map<Matrix<double, N, N>>& H, Map<Matrix<double, N, 1>>& b) {
    Matrix<double, 2, 1> omega_r = -O * e;
    if (robust) {
        Matrix2d W = rho1 * O;
        omega_r *= rho1;
        b.noalias() += B.transpose() * omega_r;
        H.noalias() += B.transpose() * W * B;
    } else {
        b.noalias() += B.transpose() * omega_r;
        H.noalias() += B.transpose() * O * B;
    }
}

static double dot2(bool fused, double a0, double b0, double a1, double b1) {
    double p0 = a0 * b0;
    return fused ? fma(a1, b1, p0) : p0 + a1 * b1;
}
static bool fusedRow(int mode, int i, int N) { return mode == 1 || (mode == 2 && i < N - (N % 2)); }

template <int N>
void run(bool robust) {
    std::mt19937_64 g(7);
    std::uniform_real_distribution<double> u(-3, 3);
    const int T = 20000;
    int uH[3] = {0, 0, 0}, ub[3] = {0, 0, 0}, bH[3] = {0, 0, 0}, bb[3] = {0, 0, 0};
    for (int t = 0; t < T; ++t) {
        Matrix<double, 2, N> A;
        for (int q = 0; q < 2 * N; ++q) A.data()[q] = u(g) * std::exp(u(g));
        Matrix2d O = Matrix2d::Identity() * std::exp(u(g));
        double rho1 = std::fabs(u(g)) / 3;
        Vector2d e(u(g), u(g));
        Matrix2d W = robust ? Matrix2d(rho1 * O) : O;
        double H0[N * N], b0[N];
        for (int q = 0; q < N * N; ++q) H0[q] = u(g);
        for (int q = 0; q < N; ++q) b0[q] = u(g);
        // unary
        {
            double Hd[N * N], bd[N];
            for (int q = 0; q < N * N; ++q) Hd[q] = H0[q];
            for (int q = 0; q < N; ++q) bd[q] = b0[q];
            Map<Matrix<double, N, N>> H(Hd); Map<Matrix<double, N, 1>> b(bd);
            unaryEigen<N>(robust, A, O, e, rho1, H, b);
            for (int m = 0; m < 3; ++m) {
                double sA[2 * N], AtO[2 * N], M[2 * N];
                for (int q = 0; q < 2 * N; ++q) sA[q] = robust ? rho1 * A.data()[q] : A.data()[q];
                bool badb = false, badH = false;
                for (int i = 0; i < N; ++i) for (int j = 0; j < 2; ++j) {
                    bool F = fusedRow(m, i, N);
                    AtO[i + N * j] = dot2(F, sA[2 * i], O(0, j), sA[1 + 2 * i], O(1, j));
                    M[i + N * j] = dot2(F, A(0, i), W(0, j), A(1, i), W(1, j));
                }
                for (int i = 0; i < N; ++i) if (b0[i] - dot2(fusedRow(m, i, N), AtO[i], e(0), AtO[i + N], e(1)) != bd[i]) badb = true;
                for (int j = 0; j < N; ++j) for (int i = 0; i < N; ++i)
                    if (H0[i + N * j] + dot2(fusedRow(m, i, N), M[i], A(0, j), M[i + N], A(1, j)) != Hd[i + N * j]) badH = true;
                ub[m] += badb; uH[m] += badH;
            }
        }
        // binary, vertex "to" free
        {
            double Hd[N * N], bd[N];
            for (int q = 0; q < N * N; ++q) Hd[q] = H0[q];
            for (int q = 0; q < N; ++q) bd[q] = b0[q];
            Map<Matrix<double, N, N>> H(Hd); Map<Matrix<double, N, 1>> b(bd);
            binaryEigen<N>(robust, A, O, e, rho1, H, b);
            double r0 = -(O(0, 0) * e(0)), r1 = -(O(1, 1) * e(1));   // diagonal Omega: exact
            if (robust) { r0 *= rho1; r1 *= rho1; }
            for (int m = 0; m < 3; ++m) {
                double M[2 * N];
                bool badb = false, badH = false;
                for (int i = 0; i < N; ++i) {
                    if (b0[i] + dot2(fusedRow(m, i, N), A(0, i), r0, A(1, i), r1) != bd[i]) badb = true;
                    for (int j = 0; j < 2; ++j) M[i + N * j] = dot2(fusedRow(m, i, N), A(0, i), W(0, j), A(1, i), W(1, j));
                }
                for (int j = 0; j < N; ++j) for (int i = 0; i < N; ++i)
                    if (H0[i + N * j] + dot2(fusedRow(m, i, N), M[i], A(0, j), M[i + N], A(1, j)) != Hd[i + N * j]) badH = true;
                bb[m] += badb; bH[m] += badH;
            }
        }
    }
    printf("N=%d robust=%d  unary H: plain %5d fma %5d oddrow %5d | unary b: plain %5d fma %5d oddrow %5d | "
           "binary H: plain %5d fma %5d oddrow %5d | binary b: plain %5d fma %5d oddrow %5d\n",
           N, robust ? 1 : 0, uH[0], uH[1], uH[2], ub[0], ub[1], ub[2], bH[0], bH[1], bH[2], bb[0], bb[1], bb[2]);
}

int main() {
    run<6>(true); run<6>(false); run<7>(true); run<7>(false); run<3>(true); run<3>(false);
    return 0;
}
