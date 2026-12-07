//  probe_schur.cpp (scripts/oss_check/optimizer)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift). Measures how Eigen 3.4 (clang -O3,
//  arm64) evaluates the products of g2o's BlockSolver<Traits>::solve() (Thirdparty/g2o/g2o/core/block_solver.hpp,
//  the Schur complement and the back-substitution), for BlockSolver_6_3 (fixed 6x3 / 3x3 blocks, Matrix<double,3,1>
//  db, Map<Matrix<double,6,1>> Bb) and BlockSolverX (MatrixXd / VectorXd, Map<VectorXd> Bb), with the pose block
//  of the landmark edges 6 x 3 (VertexSE3Expmap / VertexPose with VertexSBAPointXYZ):
//    P1  db = Dinv * db                               (aliasing: evaluated into a temporary, then assigned)
//    P2  BDinv = Bi * Dinv
//    P3  Bb.noalias() += Bi * db                       (Bb: map of _coefficients + rowBase, rowBase even or odd)
//    P4  Hi1i2.noalias() -= BDinv * Bj^T
//    P5  cl.segment(l) += Bi^T * cp.segment(p)          (_HplCCS->rightMultiply, internal::atxpy)
//    P6  xl.segment(l) += Dinv * cl.segment(l)           (_DInvSchur->multiply, internal::axpy)
//  against candidate evaluation orders, written out in scalar code (compiled with -ffp-contract=off, fma explicit):
//    swift   what G2oOptimizer.swift does (left-to-right sums over k without FMA; gemvT sequential)
//    eigen   the hypothesis: column-major lhs (P1, P2, P3, P4, P6): the destination rows Eigen covers with 2-wide
//            packets are a fused chain s = l0 r0, s = fma(lk, rk, s); the other rows (odd tail of a fixed size,
//            the unaligned head / tail of a dynamic destination) a scalar redux of the products, as a tree
//            p0 + (p1 + p2) for fixed sizes (unrolled) or sequential (p0 + p1) + p2 for dynamic sizes; then
//            dst + s / dst - s. The packet rows start at row 0 whatever the destination's alignment (fixed: unaligned
//            packets of the unrolled lazy product; dynamic matrix * vector: Eigen's column-major GEMV kernel, a
//            GemvProduct, not the lazy product). Row-major lhs (P5, the transposed block): fixed: every coefficient
//            a vectorised redux of the 6 products, packets q0 = (p0, p1), q1, q2: q0 + (q1 + q2), lane0 + lane1;
//            dynamic: the row-major GEMV kernel, two lanes each a fused chain from 0 over the even / odd k,
//            lane0 + lane1; then dst + s.
//  Reported: mismatching coefficients (of all samples) per product, block solver, destination parity, candidate.
//  Build: xcrun --sdk macosx clang++ -arch arm64 -std=c++14 -O3 -DNDEBUG \
//           -I$HOME/.orbslam3-upstream/upstream/eigen-3.4.0 probe_schur.cpp -o probe_schur
//         (the same Eigen and flags as the oracle; the candidates are in a separate translation unit-free form,
//          their contraction is disabled per function with #pragma clang fp contract(off))
//  This file is part of the verification of a translation of ORB-SLAM3 (GPLv3 or later).
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Eigen: MPL2.
#include <Eigen/Core>
#include <Eigen/LU>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <random>
#include <string>
#include <map>
using namespace Eigen;

#pragma clang fp contract(off)

typedef Matrix<double, 6, 3> M63;
typedef Matrix<double, 6, 6> M66;
typedef Matrix<double, 3, 3> M33;
typedef Matrix<double, 3, 1> V3;
typedef Matrix<double, 6, 1> V6;

static std::mt19937_64 rng(12345);
static double rnd() {
    std::normal_distribution<double> n(0, 1);
    std::uniform_int_distribution<int> e(-8, 8);
    return n(rng) * std::ldexp(1.0, e(rng));
}

// column-major accessors: L(i,k) = l[i + k * lr]
static double chain(const double* l, int lr, int i, const double* r, int rs, int depth) {
    double s = l[i] * r[0];
    for (int k = 1; k < depth; ++k) s = std::fma(l[i + k * lr], r[k * rs], s);
    return s;
}
static double tree3(double p0, double p1, double p2) { return p0 + (p1 + p2); }
static double seq(const double* p, int n) { double s = p[0]; for (int k = 1; k < n; ++k) s = s + p[k]; return s; }
static double swiftSum3(double p0, double p1, double p2) { return (p0 + p1) + p2; }

struct Count { long n = 0, swift = 0, eigen = 0; };
static std::map<std::string, Count> counts;
static void tally(const std::string& key, double ref, double sw, double eg) {
    Count& c = counts[key];
    c.n++;
    if (std::memcmp(&ref, &sw, 8) != 0) c.swift++;
    if (std::memcmp(&ref, &eg, 8) != 0) c.eigen++;
}

// rows of a destination of `rows` doubles that Eigen covers with packets: rows 0 .. 2*floor(rows/2) - 1 from index 0,
// whatever the address parity: fixed size -> the unrolled lazy product with unaligned packets; dynamic (MatrixXd *
// VectorXd is a GemvProduct) -> the column-major GEMV kernel, which loads and stores res unaligned from row 0.
static bool packetRow(bool fixed, int rows, int par, int i) {
    (void)fixed; (void)par;
    return i < (rows / 2) * 2;
}

template <bool FIXED>
static void run(int samples) {
    const char* tag = FIXED ? "6_3" : "X";
    double* buf = (double*)aligned_alloc(16, 64 * sizeof(double));   // _coefficients / _x / cl stand-in
    for (int s = 0; s < samples; ++s) {
        double Bi[18], Bj[18], Dv[9], dbv[3], Hv[36], cpv[6];
        for (double& x : Bi) x = rnd();
        for (double& x : Bj) x = rnd();
        for (double& x : Dv) x = rnd();
        for (double& x : dbv) x = rnd();
        for (double& x : Hv) x = rnd();
        for (double& x : cpv) x = rnd();
        // ---- Eigen, the exact types of block_solver.hpp / matrix_operations.h
        double e_db[3], e_BD[18], e_H[36];
        if (FIXED) {
            M33 Dinv = Map<M33>(Dv);
            V3 db = Map<V3>(dbv);
            db = Dinv * db;                                   // P1
            for (int i = 0; i < 3; ++i) e_db[i] = db[i];
            M63 B1 = Map<M63>(Bi), B2 = Map<M63>(Bj);
            M63 BDinv = B1 * Dinv;                            // P2
            for (int i = 0; i < 18; ++i) e_BD[i] = BDinv.data()[i];
            M66 H = Map<M66>(Hv);
            H.noalias() -= BDinv * B2.transpose();            // P4
            for (int i = 0; i < 36; ++i) e_H[i] = H.data()[i];
        } else {
            MatrixXd Dinv = Map<M33>(Dv);
            VectorXd db = Map<V3>(dbv);
            db = Dinv * db;
            for (int i = 0; i < 3; ++i) e_db[i] = db[i];
            MatrixXd B1 = Map<M63>(Bi), B2 = Map<M63>(Bj);
            MatrixXd BDinv = B1 * Dinv;
            for (int i = 0; i < 18; ++i) e_BD[i] = BDinv.data()[i];
            MatrixXd H = Map<M66>(Hv);
            H.noalias() -= BDinv * B2.transpose();
            for (int i = 0; i < 36; ++i) e_H[i] = H.data()[i];
        }
        // P1 candidates
        for (int i = 0; i < 3; ++i) {
            double p0 = Dv[i] * dbv[0], p1 = Dv[i + 3] * dbv[1], p2 = Dv[i + 6] * dbv[2];
            double sw = swiftSum3(p0, p1, p2);
            double eg = packetRow(FIXED, 3, 0, i) ? chain(Dv, 3, i, dbv, 1, 3) : (FIXED ? tree3(p0, p1, p2) : swiftSum3(p0, p1, p2));
            tally(std::string("P1 db=Dinv*db ") + tag, e_db[i], sw, eg);
        }
        // P2
        for (int c = 0; c < 3; ++c) for (int i = 0; i < 6; ++i) {
            double p0 = Bi[i] * Dv[c * 3], p1 = Bi[i + 6] * Dv[c * 3 + 1], p2 = Bi[i + 12] * Dv[c * 3 + 2];
            double sw = swiftSum3(p0, p1, p2);
            double eg = chain(Bi, 6, i, Dv + c * 3, 1, 3);
            tally(std::string("P2 BDinv=Bi*Dinv ") + tag, e_BD[i + 6 * c], sw, eg);
        }
        // P4 (with the Eigen BDinv as input for both candidates)
        for (int c = 0; c < 6; ++c) for (int i = 0; i < 6; ++i) {
            double p0 = e_BD[i] * Bj[c], p1 = e_BD[i + 6] * Bj[c + 6], p2 = e_BD[i + 12] * Bj[c + 12];
            double sw = Hv[i + 6 * c] - swiftSum3(p0, p1, p2);
            double eg = Hv[i + 6 * c] - chain(e_BD, 6, i, Bj + c, 6, 3);
            tally(std::string("P4 H-=BDinv*Bj^T ") + tag, e_H[i + 6 * c], sw, eg);
        }
        // P3, P5, P6 at both destination parities
        for (int par = 0; par < 2; ++par) {
            double* d = buf + 2 + par;
            for (int i = 0; i < 6; ++i) d[i] = rnd();
            double d0[6]; std::memcpy(d0, d, sizeof d0);
            double e3[6];
            if (FIXED) {
                Map<V6> Bb(d);
                M63 B1 = Map<M63>(Bi);
                V3 db = Map<V3>(dbv);
                Bb.noalias() += B1 * db;                      // P3
            } else {
                Map<VectorXd> Bb(d, 6);
                MatrixXd B1 = Map<M63>(Bi);
                VectorXd db = Map<V3>(dbv);
                Bb.noalias() += B1 * db;
            }
            std::memcpy(e3, d, sizeof e3);
            for (int i = 0; i < 6; ++i) {
                double p0 = Bi[i] * dbv[0], p1 = Bi[i + 6] * dbv[1], p2 = Bi[i + 12] * dbv[2];
                double sw = d0[i] + swiftSum3(p0, p1, p2);
                double eg = d0[i] + (packetRow(FIXED, 6, par, i) ? chain(Bi, 6, i, dbv, 1, 3) : (FIXED ? tree3(p0, p1, p2) : swiftSum3(p0, p1, p2)));
                tally(std::string("P3 Bb+=Bi*db ") + tag + " par" + std::to_string(par), e3[i], sw, eg);
            }
            // P5: y.segment<3>(yoff) += A^T * x.segment<6>(xoff) (atxpy), y = d (parity par), x = cpv
            for (int i = 0; i < 3; ++i) d[i] = d0[i];
            double* x = buf + 20;   // aligned source
            for (int i = 0; i < 6; ++i) x[i] = cpv[i];
            {
                Map<VectorXd> destVec(d, 3);
                Map<const VectorXd> srcVec(x, 6);
                if (FIXED) {
                    M63 A = Map<M63>(Bi);
                    destVec.segment<3>(0) += A.transpose() * srcVec.segment<6>(0);
                } else {
                    MatrixXd A = Map<M63>(Bi);
                    destVec.segment(0, A.cols()) += A.transpose() * srcVec.segment(0, A.rows());
                }
            }
            for (int i = 0; i < 3; ++i) {
                double p[6];
                for (int k = 0; k < 6; ++k) p[k] = Bi[k + 6 * i] * cpv[k];
                double sw = d0[i] + seq(p, 6);
                double q0a = p[0], q0b = p[1], q1a = p[2], q1b = p[3], q2a = p[4], q2b = p[5];
                double ra, rb;
                if (FIXED) { ra = q0a + (q1a + q2a); rb = q0b + (q1b + q2b); }
                else {
                    // row-major GEMV kernel (Transpose<MatrixXd> * vector): two lanes, each a fused chain from 0
                    ra = std::fma(Bi[4 + 6 * i], cpv[4], std::fma(Bi[2 + 6 * i], cpv[2], std::fma(Bi[0 + 6 * i], cpv[0], 0.0)));
                    rb = std::fma(Bi[5 + 6 * i], cpv[5], std::fma(Bi[3 + 6 * i], cpv[3], std::fma(Bi[1 + 6 * i], cpv[1], 0.0)));
                    (void)q0a; (void)q0b; (void)q1a; (void)q1b; (void)q2a; (void)q2b;
                }
                double eg = d0[i] + (ra + rb);
                tally(std::string("P5 cl+=Bi^T*cp ") + tag + " par" + std::to_string(par), d[i], sw, eg);
            }
            // P6: y.segment<3>(yoff) += Dinv * x.segment<3>(xoff) (axpy)
            for (int i = 0; i < 3; ++i) d[i] = d0[i];
            for (int i = 0; i < 3; ++i) x[i] = dbv[i];
            {
                Map<VectorXd> destVec(d, 3);
                Map<const VectorXd> srcVec(x, 3);
                if (FIXED) {
                    M33 A = Map<M33>(Dv);
                    destVec.segment<3>(0) += A * srcVec.segment<3>(0);
                } else {
                    MatrixXd A = Map<M33>(Dv);
                    destVec.segment(0, A.rows()) += A * srcVec.segment(0, A.cols());
                }
            }
            for (int i = 0; i < 3; ++i) {
                double p0 = Dv[i] * dbv[0], p1 = Dv[i + 3] * dbv[1], p2 = Dv[i + 6] * dbv[2];
                double sw = d0[i] + swiftSum3(p0, p1, p2);
                double eg = d0[i] + (packetRow(FIXED, 3, par, i) ? chain(Dv, 3, i, dbv, 1, 3) : (FIXED ? tree3(p0, p1, p2) : swiftSum3(p0, p1, p2)));
                tally(std::string("P6 xl+=Dinv*cl ") + tag + " par" + std::to_string(par), d[i], sw, eg);
            }
        }
    }
    free(buf);
}

int main(int argc, char** argv) {
    int samples = argc > 1 ? atoi(argv[1]) : 20000;
    run<true>(samples);
    run<false>(samples);
    printf("%-30s %10s %10s %10s\n", "product", "coeffs", "swift", "eigen");
    bool ok = true;
    for (auto& kv : counts) {
        printf("%-30s %10ld %10ld %10ld\n", kv.first.c_str(), kv.second.n, kv.second.swift, kv.second.eigen);
        if (kv.second.eigen) ok = false;
    }
    printf(ok ? "PROBE: the eigen hypothesis matches every coefficient\n" : "PROBE: the eigen hypothesis does NOT match\n");
    return ok ? 0 : 1;
}
