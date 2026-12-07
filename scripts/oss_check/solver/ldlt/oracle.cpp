//
//  oracle.cpp (scripts/oss_check/solver/ldlt)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "solver": g2o's
//  LinearSolverEigen<MatrixXd> (Eigen 3.4 SimplicialLDLT<SparseMatrix<double>, Upper>, AMD ordering), as
//  ORB-SLAM3's copy of g2o compiles it (clang -O3, arm64), on random block-sparse symmetric systems:
//  1 to 220 block columns of size 6, 7 or mixed 3/6/7/9/15, sparse or half-dense upper block patterns
//  (some allocated blocks exactly zero), diagonally dominant values (sometimes one negative pivot).
//  Each case is solved twice with the same pattern (first solve: setFromTriplets + analyzePattern;
//  second: values only). Writes <out>/cases.bin: blocks, b, then ok, x, the permutation Pinv and D.
//    oracle [cases] [out dir]
//
//  This file is part of the verification of a translation of ORB-SLAM3 (GPLv3 or later).
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Eigen: MPL2.
//
#include <Eigen/Core>
#include <cstdio>
#include <random>
#include <vector>
#include <string>
#include "Thirdparty/g2o/g2o/core/sparse_block_matrix.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_eigen.h"
using namespace g2o;
struct LS : public LinearSolverEigen<Eigen::MatrixXd> {
  const int* pinv() { return _cholesky.permutationPinv().indices().data(); }
  int info() { return (int)_cholesky.info(); }
  Eigen::VectorXd D() { return _cholesky.vectorD(); }
};
int main(int argc, char** argv) {
  int T = argc > 1 ? atoi(argv[1]) : 300;
  std::string dir = argc > 2 ? argv[2] : "."; FILE* f = fopen((dir + "/cases.bin").c_str(), "wb");
  std::mt19937_64 g(12345);
  std::uniform_real_distribution<double> u(-1, 1);
  fwrite(&T, 4, 1, f);
  for (int t = 0; t < T; ++t) {
    int nb = 1 + (int)(g() % (t < 100 ? 20 : 220));
    int mode = (int)(g() % 4);
    std::vector<int> dims(nb);
    const int choices[5] = {3, 6, 7, 9, 15};
    for (int i = 0; i < nb; ++i) dims[i] = mode == 0 ? 6 : (mode == 1 ? 7 : choices[g() % 5]);
    std::vector<int> rbi(nb);
    int s = 0;
    for (int i = 0; i < nb; ++i) { s += dims[i]; rbi[i] = s; }
    SparseBlockMatrix<Eigen::MatrixXd> A(rbi.data(), rbi.data(), nb, nb);
    double density = (g() % 3 == 0) ? 0.5 : (3.0 / nb);
    std::vector<std::pair<int,int>> blocks;
    for (int c = 0; c < nb; ++c)
      for (int r = 0; r <= c; ++r)
        if (r == c || u(g) * 0.5 + 0.5 < density) blocks.push_back({r, c});
    int nblk = (int)blocks.size();
    fwrite(&nb, 4, 1, f); fwrite(dims.data(), 4, nb, f); fwrite(&nblk, 4, 1, f);
    int n = s;
    for (int rep = 0; rep < 2; ++rep) {
      // values: off-diagonal random (some blocks zero), diagonal blocks symmetric and dominant (sometimes negative)
      std::vector<double> rowsum(n, 0.0);
      for (auto& bc : blocks) {
        int r = bc.first, c = bc.second;
        Eigen::MatrixXd* m = A.block(r, c, true);
        if (r != c) {
          bool zero = (g() % 10 == 0);
          for (int q = 0; q < m->size(); ++q) m->data()[q] = zero ? 0.0 : u(g) * std::exp(3 * u(g));
          for (int cc = 0; cc < m->cols(); ++cc) for (int rr = 0; rr < m->rows(); ++rr) {
            rowsum[A.rowBaseOfBlock(r) + rr] += std::fabs((*m)(rr, cc));
            rowsum[A.colBaseOfBlock(c) + cc] += std::fabs((*m)(rr, cc));
          }
        }
      }
      for (auto& bc : blocks) {
        int r = bc.first, c = bc.second;
        if (r != c) continue;
        Eigen::MatrixXd* m = A.block(r, c, true);
        int d = (int)m->rows();
        for (int cc = 0; cc < d; ++cc) for (int rr = 0; rr <= cc; ++rr) { double v = u(g); (*m)(rr, cc) = v; (*m)(cc, rr) = v; }
        bool neg = (g() % 7 == 0);
        for (int q = 0; q < d; ++q) {
          double base = 0; for (int cc = 0; cc < d; ++cc) if (cc != q) base += std::fabs((*m)(q, cc));
          (*m)(q, q) = (neg && q == 0 ? -1 : 1) * (rowsum[A.rowBaseOfBlock(r) + q] + base + std::exp(2 * u(g)));
        }
      }
      // write blocks
      for (auto& bc : blocks) {
        int r = bc.first, c = bc.second;
        Eigen::MatrixXd* m = A.block(r, c, false);
        fwrite(&r, 4, 1, f); fwrite(&c, 4, 1, f); fwrite(m->data(), 8, m->size(), f);
      }
      std::vector<double> b(n), x(n, 0.0);
      for (int i = 0; i < n; ++i) b[i] = u(g) * std::exp(2 * u(g));
      fwrite(b.data(), 8, n, f);
      static LS* ls = nullptr;
      if (rep == 0) { delete ls; ls = new LS(); ls->init(); }
      bool ok = ls->solve(A, x.data(), b.data());
      int oki = ok ? 1 : 0;
      fwrite(&oki, 4, 1, f);
      fwrite(x.data(), 8, n, f);
      fwrite(ls->pinv(), 4, n, f);
      { Eigen::VectorXd dd = ls->D(); fwrite(dd.data(), 8, n, f); }
    }
  }
  fclose(f);
  printf("wrote %d cases\n", T);
  return 0;
}
