//  probe_offdiag.cpp (scripts/oss_check/optimizer-visual)
//  phonevio: extends probe_assembly.cpp. Measures how Eigen 3.4 (clang -O3, arm64) evaluates the
//  products of g2o's BaseUnaryEdge / BaseBinaryEdge::constructQuadraticForm for fixed sizes, all blocks:
//    unary:   b -= rho1 A^T O e (robust) / A^T O e ;  H += A^T W A
//    binary:  omega_r = -O e (* rho1) ; from: b += A^T omega_r ; H_ii += AtO A (AtO = A^T O) / A^T W A
//             off-diagonal: _hessian += AtO B / A^T W B, _hessianTransposed += B^T AtO^T / B^T W A
//             to: b += B^T omega_r ; H_jj += B^T O B / B^T W B
//  with A: D x Ni, B: D x Nj, O symmetric D x D (diagonal or full), W = rho1 O.
//  Candidates per product (applied to every product of an expression):
//    0 lin     s = a0 b0; s += ak bk (left to right, no FMA: the port before this probe)
//    1 tree    Eigen's unrolled redux tree without FMA (p0 + p1 for D = 2; p0 + (p1 + p2) for D = 3)
//    2 fma     s = a0 b0; s = fma(ak, bk, s) for every row
//    3 eigen   the hypothesis: X^T * Omega and X^T * vector (X^T row-major: each coefficient a vectorised redux
//              sum, see vecRedux); (col-major temporary) * Y: fma chain for the rows Eigen handles as 2-wide
//              packets, tree for the last row if rows is odd ("oddrow"); B^T * AtO^T: tree
//  Counts are mismatching samples (of 20000) per block.
//  Result (measured 2026-12-03): candidate 3 ("eigen") is 0 for every block, shape (D = 2/3/6/7),
//  information (diagonal and full) and robust / non-robust; G2oOptimizer.swift implements it
//  (eigenXtM, eigenLazyMul, eigenTreeMul). The earlier "oddrow" rule of probe_assembly.cpp is the same
//  for D = 2 with a diagonal Omega, except for b += J^T omega_r and the non-robust B^T AtO^T (plain).
//  Build: xcrun --sdk macosx clang++ -arch arm64 -std=c++14 -O3 -DNDEBUG -ffp-contract=off \
//           -I$HOME/.orbslam3-upstream/upstream/eigen-3.4.0 probe_offdiag.cpp -o probe_offdiag
//  This file is part of the verification of a translation of ORB-SLAM3 (GPLv3 or later).
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Eigen: MPL2.
#include <Eigen/Core>
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
using namespace Eigen;

static double treeSum(const double* p, int n) {
    if (n == 1) return p[0];
    int h = n / 2;
    return treeSum(p, h) + treeSum(p + h, n - h);
}
// Eigen's LinearVectorizedTraversal redux sum with Packet2d, complete unrolling: packets of two products
// combined as a tree (half / half), predux = lane0 + lane1, then + the odd remainder.
static void vecTree(const double* p, int start, int n, double& l0, double& l1) {
    if (n == 1) { l0 = p[2 * start]; l1 = p[2 * start + 1]; return; }
    int h = n / 2; double a0, a1, b0, b1;
    vecTree(p, start, h, a0, a1); vecTree(p, start + h, n - h, b0, b1);
    l0 = a0 + b0; l1 = a1 + b1;
}
static double vecRedux(const double* p, int n) {
    int np = n / 2;
    if (np == 0) return treeSum(p, n);
    double l0, l1; vecTree(p, 0, np, l0, l1);
    double r = l0 + l1;
    if (2 * np != n) r = r + treeSum(p + 2 * np, n - 2 * np);
    return r;
}
// out(r x c) = L(r x k) * R(k x c), all column-major
static void cand(int mode, const double* L, const double* R, int r, int k, int c, double* out) {
    for (int j = 0; j < c; ++j) for (int i = 0; i < r; ++i) {
        double p[32];
        for (int q = 0; q < k; ++q) p[q] = L[i + r * q] * R[q + k * j];
        double s;
        bool fused = mode == 2 || (mode == 3 && i < r - (r % 2));
        if (fused) { s = p[0]; for (int q = 1; q < k; ++q) s = fma(L[i + r * q], R[q + k * j], s); }
        else if (mode == 4) s = vecRedux(p, k);
        else if (mode == 1 || mode == 3) s = treeSum(p, k);
        else { s = p[0]; for (int q = 1; q < k; ++q) s = s + p[q]; }
        out[i + r * j] = s;
    }
}
static int S1(int m) { return m == 3 ? 4 : m; }
static void transp(const double* a, int r, int c, double* out) { for (int i = 0; i < r; ++i) for (int j = 0; j < c; ++j) out[j + c * i] = a[i + r * j]; }

template <int D, int Ni, int Nj>
struct Probe {
    typedef Matrix<double, D, Ni> MA; typedef Matrix<double, D, Nj> MB; typedef Matrix<double, D, D> MO;
    __attribute__((noinline)) static void eigenUnary(bool robust, const MA& A, const MO& O, const Matrix<double, D, 1>& e, double rho1,
                                                     Matrix<double, Ni, Ni>& H, Matrix<double, Ni, 1>& b) {
        if (robust) { MO W = rho1 * O; b.noalias() -= rho1 * A.transpose() * O * e; H.noalias() += A.transpose() * W * A; }
        else { b.noalias() -= A.transpose() * O * e; H.noalias() += A.transpose() * O * A; }
    }
    __attribute__((noinline)) static void eigenBinary(bool robust, bool transposed, const MA& A, const MB& B, const MO& O,
                                                      const Matrix<double, D, 1>& e, double rho1,
                                                      Matrix<double, Ni, Ni>& Hii, Matrix<double, Ni, 1>& bi,
                                                      Matrix<double, Ni, Nj>& Hij, Matrix<double, Nj, Ni>& HjiT,
                                                      Matrix<double, Nj, Nj>& Hjj, Matrix<double, Nj, 1>& bj) {
        Matrix<double, D, 1> omega_r = -O * e;
        if (!robust) {
            Matrix<double, Ni, D> AtO = A.transpose() * O;
            bi.noalias() += A.transpose() * omega_r;
            Hii.noalias() += AtO * A;
            if (transposed) HjiT.noalias() += B.transpose() * AtO.transpose(); else Hij.noalias() += AtO * B;
            bj.noalias() += B.transpose() * omega_r;
            Hjj.noalias() += B.transpose() * O * B;
        } else {
            MO W = rho1 * O;
            omega_r *= rho1;
            bi.noalias() += A.transpose() * omega_r;
            Hii.noalias() += A.transpose() * W * A;
            if (transposed) HjiT.noalias() += B.transpose() * W * A; else Hij.noalias() += A.transpose() * W * B;
            bj.noalias() += B.transpose() * omega_r;
            Hjj.noalias() += B.transpose() * W * B;
        }
    }
    static bool neq(const double* a, const double* b, int n) { for (int i = 0; i < n; ++i) if (a[i] != b[i]) return true; return false; }
    static void add(double* h, const double* t, int n, double sign = 1) { for (int i = 0; i < n; ++i) h[i] = sign > 0 ? h[i] + t[i] : h[i] - t[i]; }

    static void run(bool fullO, bool robust) {
        std::mt19937_64 g(11 + D * 100 + Ni * 10 + Nj);
        std::uniform_real_distribution<double> u(-3, 3);
        const int T = 20000;
        const char* names[] = {"unary H", "unary b", "Hii", "bi", "Hij", "HjiT", "Hjj", "bj"};
        int cnt[8][4] = {};
        for (int t = 0; t < T; ++t) {
            MA A; MB B; MO O;
            for (int q = 0; q < A.size(); ++q) A.data()[q] = u(g) * std::exp(u(g));
            for (int q = 0; q < B.size(); ++q) B.data()[q] = u(g) * std::exp(u(g));
            O.setZero();
            if (fullO) { Matrix<double, D, D> M; for (int q = 0; q < D * D; ++q) M.data()[q] = u(g); O = M * M.transpose(); }
            else for (int q = 0; q < D; ++q) O(q, q) = std::exp(u(g));
            double rho1 = std::fabs(u(g)) / 3;
            Matrix<double, D, 1> e; for (int q = 0; q < D; ++q) e(q) = u(g);
            MO W = robust ? MO(rho1 * O) : O;
            Matrix<double, Ni, Ni> H0i; Matrix<double, Nj, Nj> H0j; Matrix<double, Ni, Nj> H0ij; Matrix<double, Nj, Ni> H0ji;
            Matrix<double, Ni, 1> b0i; Matrix<double, Nj, 1> b0j;
            for (int q = 0; q < H0i.size(); ++q) H0i.data()[q] = u(g);
            for (int q = 0; q < H0j.size(); ++q) H0j.data()[q] = u(g);
            for (int q = 0; q < H0ij.size(); ++q) H0ij.data()[q] = u(g);
            for (int q = 0; q < H0ji.size(); ++q) H0ji.data()[q] = u(g);
            for (int q = 0; q < Ni; ++q) b0i(q) = u(g);
            for (int q = 0; q < Nj; ++q) b0j(q) = u(g);
            // Eigen
            Matrix<double, Ni, Ni> Hu = H0i; Matrix<double, Ni, 1> bu = b0i;
            eigenUnary(robust, A, O, e, rho1, Hu, bu);
            Matrix<double, Ni, Ni> Hii = H0i; Matrix<double, Ni, 1> bi = b0i; Matrix<double, Ni, Nj> Hij = H0ij;
            Matrix<double, Nj, Ni> HjiT = H0ji; Matrix<double, Nj, Nj> Hjj = H0j; Matrix<double, Nj, 1> bj = b0j;
            Matrix<double, Ni, Ni> Hii2 = H0i; Matrix<double, Ni, 1> bi2 = b0i; Matrix<double, Ni, Nj> Hij2 = H0ij;
            Matrix<double, Nj, Ni> HjiT2 = H0ji; Matrix<double, Nj, Nj> Hjj2 = H0j; Matrix<double, Nj, 1> bj2 = b0j;
            eigenBinary(robust, false, A, B, O, e, rho1, Hii, bi, Hij, HjiT, Hjj, bj);
            eigenBinary(robust, true, A, B, O, e, rho1, Hii2, bi2, Hij2, HjiT2, Hjj2, bj2);
            double At[Ni * D], Bt[Nj * D];
            transp(A.data(), D, Ni, At); transp(B.data(), D, Nj, Bt);
            for (int m = 0; m < 4; ++m) {
                // unary
                {
                    double sAt[Ni * D]; for (int q = 0; q < Ni * D; ++q) sAt[q] = robust ? rho1 * At[q] : At[q];
                    double AtO[Ni * D], v[Ni], AtW[Ni * D], t[Ni * Ni];
                    cand(S1(m), sAt, O.data(), Ni, D, D, AtO); cand(m, AtO, e.data(), Ni, D, 1, v);
                    double b[Ni]; for (int q = 0; q < Ni; ++q) b[q] = b0i(q) - v[q];
                    cand(S1(m), At, W.data(), Ni, D, D, AtW); cand(m, AtW, A.data(), Ni, D, Ni, t);
                    double H[Ni * Ni]; for (int q = 0; q < Ni * Ni; ++q) H[q] = H0i.data()[q] + t[q];
                    cnt[0][m] += neq(H, Hu.data(), Ni * Ni); cnt[1][m] += neq(b, bu.data(), Ni);
                }
                // binary
                {
                    double Oneg[D * D]; for (int q = 0; q < D * D; ++q) Oneg[q] = -O.data()[q];
                    double om[D]; cand(m, Oneg, e.data(), D, D, 1, om);
                    if (robust) for (int q = 0; q < D; ++q) om[q] *= rho1;
                    double AtW[Ni * D], BtW[Nj * D], t1[Ni * Ni], t2[Ni * Nj], t3[Nj * Ni], t4[Nj * Nj], v1[Ni], v2[Nj];
                    cand(S1(m), At, W.data(), Ni, D, D, AtW); cand(S1(m), Bt, W.data(), Nj, D, D, BtW);
                    cand(m, AtW, A.data(), Ni, D, Ni, t1);
                    cand(m, AtW, B.data(), Ni, D, Nj, t2);
                    if (robust) cand(m, BtW, A.data(), Nj, D, Ni, t3);
                    else { double AtWt[D * Ni]; transp(AtW, Ni, D, AtWt); cand(m == 3 ? 1 : m, Bt, AtWt, Nj, D, Ni, t3); }
                    cand(m, BtW, B.data(), Nj, D, Nj, t4);
                    cand(S1(m), At, om, Ni, D, 1, v1); cand(S1(m), Bt, om, Nj, D, 1, v2);
                    double h[64 * 64];
                    for (int q = 0; q < Ni * Ni; ++q) h[q] = H0i.data()[q] + t1[q]; cnt[2][m] += neq(h, Hii.data(), Ni * Ni);
                    for (int q = 0; q < Ni; ++q) h[q] = b0i(q) + v1[q]; cnt[3][m] += neq(h, bi.data(), Ni);
                    for (int q = 0; q < Ni * Nj; ++q) h[q] = H0ij.data()[q] + t2[q]; cnt[4][m] += neq(h, Hij.data(), Ni * Nj);
                    for (int q = 0; q < Nj * Ni; ++q) h[q] = H0ji.data()[q] + t3[q]; cnt[5][m] += neq(h, HjiT2.data(), Nj * Ni);
                    for (int q = 0; q < Nj * Nj; ++q) h[q] = H0j.data()[q] + t4[q]; cnt[6][m] += neq(h, Hjj.data(), Nj * Nj);
                    for (int q = 0; q < Nj; ++q) h[q] = b0j(q) + v2[q]; cnt[7][m] += neq(h, bj.data(), Nj);
                }
            }
        }
        printf("D=%d Ni=%d Nj=%d %s robust=%d (lin/tree/fma/eigen):", D, Ni, Nj, fullO ? "fullO" : "diagO", robust ? 1 : 0);
        for (int s = 0; s < 8; ++s) printf("  %s %d/%d/%d/%d", names[s], cnt[s][0], cnt[s][1], cnt[s][2], cnt[s][3]);
        printf("\n");
    }
};

int main() {
    for (int r = 0; r < 2; ++r) {
        Probe<2, 3, 6>::run(false, r); Probe<2, 3, 7>::run(false, r); Probe<2, 6, 3>::run(false, r); Probe<2, 6, 6>::run(false, r);
        Probe<2, 3, 6>::run(true, r);
        Probe<3, 3, 3>::run(true, r); Probe<3, 3, 3>::run(false, r);
        Probe<6, 4, 4>::run(true, r); Probe<6, 4, 4>::run(false, r);
        Probe<7, 7, 7>::run(true, r); Probe<7, 7, 7>::run(false, r);
    }
    return 0;
}
