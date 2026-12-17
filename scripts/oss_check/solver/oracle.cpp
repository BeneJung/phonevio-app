// oracle.cpp (phonevio, OrbSlamSwift verification, unit "solver": G2oCore.swift + G2oOptimizer.swift)
//
// C++ oracle that runs ORB-SLAM3's g2o (C++ build) (Thirdparty/g2o of ~/.orbslam3-upstream/src/ORB_SLAM3,
// linked from liborbslam3.a; the header templates BaseVertex / Base*Edge / BlockSolver /
// LinearSolverDense / LinearSolverEigen are instantiated here, compiled like the library: clang -O3,
// default fp-contract=on) on seeded least-squares problems, and writes
//   <out>/problems.txt        every problem exactly (doubles as C99 hex floats, %a)
//   <out>/oracle_results.txt  per problem: a traced run (OptimizationAlgorithm::init + solve(i) per
//                             iteration as SparseOptimizer::optimize does it; after every iteration
//                             the result code, activeRobustChi2 (after computeActiveErrors),
//                             currentLambda and levenbergIteration), the return value and the final
//                             estimates; then a plain run with SparseOptimizer::optimize (return
//                             value, estimates, per-edge chi2 of the active edges without recomputing
//                             the errors, activeChi2 / activeRobustChi2 after computeActiveErrors),
//                             and optional second phases (removeEdge / removeVertex, re-initialise,
//                             optimise again) and the PoseOptimization-like rounds (setLevel(1) for
//                             outliers, setRobustKernel(0), re-initialise).
// Problem types: custom vertices / edges written here with g2o's base templates (6-dof additive
// pose, 2-dof point, 3-parameter curve, a curve vertex that writes update[2] = 0 into the solver's
// vector like VertexSim3Expmap with a fixed scale, 2D point-to-point, a 3-vertex BaseMultiEdge in
// both pose orders, unary priors, projection edges with the pose first or the point first), plus
// the library's g2o::VertexSE3Expmap and g2o::VertexSBAPointXYZ with an EdgeSE3ProjectXYZ-like
// edge. The edges have analytic Jacobians; problems named num_* use the numeric Jacobian of the
// g2o templates instead. Solvers: LinearSolverDense / LinearSolverEigen, BlockSolver_6_3 /
// BlockSolverX, Levenberg (with and without userLambdaInit) / Gauss-Newton, marginalized
// landmarks or not, Huber kernels on some edges, a fixed first pose, singular problems.
// The custom computeError / oplus / linearizeOplus bodies are compiled with
// "#pragma clang fp contract(off)" so that the Swift check (main.swift, plain Swift arithmetic)
// evaluates exactly the same values; all g2o code itself is compiled as in the library.
// <out>/micro.txt: BaseUnaryEdge::chi2 for error dimensions 1, 2, 3, 4, 6, 7, 9, 15 and Matrix3d / MatrixXd
// inverses of 3x3 blocks, compared bit-exactly by the check.
//
// Build and run: see build.sh in this folder.
//
// Part of phonevio's Swift port of ORB-SLAM3 (GPLv3, like ORB-SLAM3). g2o: BSD licence,
// Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat, Kurt Konolige, and
// Wolfram Burgard.

#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cmath>
#include <string>
#include <vector>
#include <iostream>
#include <Eigen/Core>
#include "Thirdparty/g2o/g2o/core/sparse_optimizer.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_gauss_newton.h"
#include "Thirdparty/g2o/g2o/core/base_vertex.h"
#include "Thirdparty/g2o/g2o/core/base_unary_edge.h"
#include "Thirdparty/g2o/g2o/core/base_binary_edge.h"
#include "Thirdparty/g2o/g2o/core/base_multi_edge.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_eigen.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_sba.h"
using namespace g2o;
typedef Eigen::Matrix<double, 6, 1> V6;
typedef Eigen::Vector3d V3;
typedef Eigen::Vector2d V2;
typedef Eigen::Matrix<double, 1, 1> V1;

// ---------------------------------------------------------------- RNG (xorshift64)
struct RNG {
  uint64_t s;
  explicit RNG(uint64_t x) : s(x) {}
  double next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (double)(s >> 11) * (1.0 / 9007199254740992.0); }
  double u(double a, double b) { return a + (b - a) * next(); }
};

// ---------------------------------------------------------------- custom vertex types
// vtype 0: 6-dof pose, additive oplus
class VP : public BaseVertex<6, V6> {
 public:
  VP() {}
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  void setToOriginImpl() { _estimate.setZero(); }
  void oplusImpl(const double* u) {
#pragma clang fp contract(off)
    for (int i = 0; i < 6; i++) _estimate[i] = _estimate[i] + u[i];
  }
};
// vtype 1: g2o::VertexSBAPointXYZ (library)
// vtype 2: curve parameters (a, b, c), additive
class VCurve : public BaseVertex<3, V3> {
 public:
  VCurve() {}
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  void setToOriginImpl() { _estimate.setZero(); }
  void oplusImpl(const double* u) {
#pragma clang fp contract(off)
    for (int i = 0; i < 3; i++) _estimate[i] = _estimate[i] + u[i];
  }
};
// vtype 5: curve parameters whose oplus writes update[2] = 0 into the solver's vector first, as
// g2o::VertexSim3Expmap / ORB_SLAM3::VertexSim3Expmap do with _fix_scale (computeScale then reads it)
class VCurveFix : public BaseVertex<3, V3> {
 public:
  VCurveFix() {}
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  void setToOriginImpl() { _estimate.setZero(); }
  void oplusImpl(const double* u_) {
#pragma clang fp contract(off)
    Eigen::Map<V3> u(const_cast<double*>(u_));
    u[2] = 0;
    for (int i = 0; i < 3; i++) _estimate[i] = _estimate[i] + u[i];
  }
};
// vtype 3: 2D point, additive
class VPoint2 : public BaseVertex<2, V2> {
 public:
  VPoint2() {}
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  void setToOriginImpl() { _estimate.setZero(); }
  void oplusImpl(const double* u) {
#pragma clang fp contract(off)
    for (int i = 0; i < 2; i++) _estimate[i] = _estimate[i] + u[i];
  }
};
// vtype 4: g2o::VertexSE3Expmap (library); estimate stored as qx qy qz qw tx ty tz

// ---------------------------------------------------------------- custom edges
// small-angle "pose" projection used by etype 0/1/3
static void project(const double* a, const double* p, double* out) {
#pragma clang fp contract(off)
  double X0 = p[0] - a[0], X1 = p[1] - a[1], X2 = p[2] - a[2];
  double c0 = a[4] * X2 - a[5] * X1;
  double c1 = a[5] * X0 - a[3] * X2;
  double c2 = a[3] * X1 - a[4] * X0;
  double Y0 = X0 + c0, Y1 = X1 + c1, Y2 = X2 + c2;
  out[0] = 500.0 * Y0 / Y2;
  out[1] = 500.0 * Y1 / Y2;
}
static const double FX = 458.654, FY = 457.296, CX = 367.215, CY = 248.375;

// etype 0: BaseBinaryEdge<2, V2, VP, VertexSBAPointXYZ> (pose first)
class EdgeObsPP : public BaseBinaryEdge<2, V2, VP, VertexSBAPointXYZ> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VP* a = static_cast<const VP*>(_vertices[0]);
    const VertexSBAPointXYZ* p = static_cast<const VertexSBAPointXYZ*>(_vertices[1]);
    double o[2];
    project(a->estimate().data(), p->estimate().data(), o);
    _error[0] = o[0] - _measurement[0];
    _error[1] = o[1] - _measurement[1];
  }
};
// etype 1: BaseBinaryEdge<2, V2, VertexSBAPointXYZ, VP> (point first, like EdgeSE3ProjectXYZ)
class EdgeObsPQ : public BaseBinaryEdge<2, V2, VertexSBAPointXYZ, VP> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VertexSBAPointXYZ* p = static_cast<const VertexSBAPointXYZ*>(_vertices[0]);
    const VP* a = static_cast<const VP*>(_vertices[1]);
    double o[2];
    project(a->estimate().data(), p->estimate().data(), o);
    _error[0] = o[0] - _measurement[0];
    _error[1] = o[1] - _measurement[1];
  }
};
// etype 2: BaseUnaryEdge<3, V3, VP>: prior on the position part
class EdgeUn : public BaseUnaryEdge<3, V3, VP> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VP* a = static_cast<const VP*>(_vertices[0]);
    for (int i = 0; i < 3; i++) _error[i] = a->estimate()[i] - _measurement[i];
  }
};
// etype 3: BaseMultiEdge<3, V3> over (VP, VP, VertexSBAPointXYZ)
class EdgeTri : public BaseMultiEdge<3, V3> {
 public:
  EdgeTri() { resize(3); }
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VP* a = static_cast<const VP*>(_vertices[0]);
    const VP* b = static_cast<const VP*>(_vertices[1]);
    const VertexSBAPointXYZ* p = static_cast<const VertexSBAPointXYZ*>(_vertices[2]);
    for (int i = 0; i < 3; i++)
      _error[i] = p->estimate()[i] - 0.5 * (a->estimate()[i] + b->estimate()[i]) - _measurement[i];
  }
};
// etype 4: BaseUnaryEdge<1, V1, VCurve>: y - exp(a x^2 + b x + c); measurement (x, y)
class EdgeCurve : public BaseUnaryEdge<1, V1, VCurve> {
 public:
  double x = 0, y = 0;
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const BaseVertex<3, V3>* v = static_cast<const BaseVertex<3, V3>*>(_vertices[0]);
    const double a = v->estimate()[0], b = v->estimate()[1], c = v->estimate()[2];
    _error[0] = y - std::exp(a * x * x + b * x + c);
  }
};
// etype 5: BaseBinaryEdge<2, V2, VPoint2, VPoint2>: (xj - xi) - m
class Edge2D : public BaseBinaryEdge<2, V2, VPoint2, VPoint2> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VPoint2* a = static_cast<const VPoint2*>(_vertices[0]);
    const VPoint2* b = static_cast<const VPoint2*>(_vertices[1]);
    for (int i = 0; i < 2; i++) _error[i] = (b->estimate()[i] - a->estimate()[i]) - _measurement[i];
  }
};
// etype 6: BaseBinaryEdge<2, V2, VertexSBAPointXYZ, VertexSE3Expmap>, like ORB_SLAM3::EdgeSE3ProjectXYZ
// with a numeric Jacobian: obs - pinhole(v1.map(v0))
class EdgeSE3Proj : public BaseBinaryEdge<2, V2, VertexSBAPointXYZ, VertexSE3Expmap> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VertexSE3Expmap* v1 = static_cast<const VertexSE3Expmap*>(_vertices[1]);
    const VertexSBAPointXYZ* v2 = static_cast<const VertexSBAPointXYZ*>(_vertices[0]);
    V3 p = v1->estimate().map(v2->estimate());
    const double z = p[2];
    _error[0] = _measurement[0] - (FX * p[0] / z + CX);
    _error[1] = _measurement[1] - (FY * p[1] / z + CY);
  }
};
// etype 7: BaseUnaryEdge<3, V3, VertexSBAPointXYZ>: prior on a (marginalized) point
class EdgePtPrior : public BaseUnaryEdge<3, V3, VertexSBAPointXYZ> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VertexSBAPointXYZ* a = static_cast<const VertexSBAPointXYZ*>(_vertices[0]);
    for (int i = 0; i < 3; i++) _error[i] = a->estimate()[i] - _measurement[i];
  }
};
// etype 8: BaseUnaryEdge<2, V2, VertexSE3Expmap>, like EdgeSE3ProjectXYZOnlyPose; measurement (u, v, Xw)
class EdgeSE3OnlyPose : public BaseUnaryEdge<2, V2, VertexSE3Expmap> {
 public:
  V3 Xw;
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  bool analytic = true;  // false: the numeric Jacobian of the g2o base template
  void linearizeOplus();
  void computeError() {
#pragma clang fp contract(off)
    const VertexSE3Expmap* v1 = static_cast<const VertexSE3Expmap*>(_vertices[0]);
    V3 p = v1->estimate().map(Xw);
    const double z = p[2];
    _error[0] = _measurement[0] - (FX * p[0] / z + CX);
    _error[1] = _measurement[1] - (FY * p[1] / z + CY);
  }
};


// ---------------------------------------------------------------- analytic Jacobians (scalar code, unfused)
// Jacobians of the small-angle projection: Jp = d proj / d point (2x3), Ja = d proj / d pose (2x6), row-major
static void projectJac(const double* a, const double* p, double* Jp, double* Ja) {
#pragma clang fp contract(off)
  double X0 = p[0] - a[0], X1 = p[1] - a[1], X2 = p[2] - a[2];
  double c0 = a[4] * X2 - a[5] * X1;
  double c1 = a[5] * X0 - a[3] * X2;
  double c2 = a[3] * X1 - a[4] * X0;
  double Y0 = X0 + c0, Y1 = X1 + c1, Y2 = X2 + c2;
  double g[2][3] = {{500.0 / Y2, 0.0, -500.0 * Y0 / (Y2 * Y2)}, {0.0, 500.0 / Y2, -500.0 * Y1 / (Y2 * Y2)}};
  double M[3][3] = {{1.0, -a[5], a[4]}, {a[5], 1.0, -a[3]}, {-a[4], a[3], 1.0}};
  double Sx[3][3] = {{0.0, X2, -X1}, {-X2, 0.0, X0}, {X1, -X0, 0.0}};
  for (int r = 0; r < 2; r++)
    for (int c = 0; c < 3; c++) {
      Jp[r * 3 + c] = (g[r][0] * M[0][c] + g[r][1] * M[1][c]) + g[r][2] * M[2][c];
      Ja[r * 6 + c] = -Jp[r * 3 + c];
      Ja[r * 6 + 3 + c] = (g[r][0] * Sx[0][c] + g[r][1] * Sx[1][c]) + g[r][2] * Sx[2][c];
    }
}
// EdgeSE3ProjectXYZ-like Jacobians: Jpt = -P R (2x3), Jpose = -P [[0,z,-y,1,0,0],[-z,0,x,0,1,0],[y,-x,0,0,0,1]] (2x6)
static void se3Jac(const SE3Quat& T, const V3& Xc, double* Jpt, double* Jpose) {
#pragma clang fp contract(off)
  const double x = T.rotation().x(), y = T.rotation().y(), z = T.rotation().z(), w = T.rotation().w();
  const double tx = 2 * x, ty = 2 * y, tz = 2 * z;
  const double twx = tx * w, twy = ty * w, twz = tz * w, txx = tx * x, txy = ty * x, txz = tz * x, tyy = ty * y, tyz = tz * y, tzz = tz * z;
  double R[3][3] = {{1 - (tyy + tzz), txy - twz, txz + twy}, {txy + twz, 1 - (txx + tzz), tyz - twx}, {txz - twy, tyz + twx, 1 - (txx + tyy)}};
  const double X = Xc[0], Y = Xc[1], Z = Xc[2];
  double P[2][3] = {{FX / Z, 0.0, -FX * X / (Z * Z)}, {0.0, FY / Z, -FY * Y / (Z * Z)}};
  double S[3][6] = {{0.0, Z, -Y, 1.0, 0.0, 0.0}, {-Z, 0.0, X, 0.0, 1.0, 0.0}, {Y, -X, 0.0, 0.0, 0.0, 1.0}};
  for (int r = 0; r < 2; r++) {
    for (int c = 0; c < 3; c++) Jpt[r * 3 + c] = -((P[r][0] * R[0][c] + P[r][1] * R[1][c]) + P[r][2] * R[2][c]);
    for (int c = 0; c < 6; c++) Jpose[r * 6 + c] = -((P[r][0] * S[0][c] + P[r][1] * S[1][c]) + P[r][2] * S[2][c]);
  }
}
void EdgeObsPP::linearizeOplus() {
  if (!analytic) { BaseBinaryEdge<2, V2, VP, VertexSBAPointXYZ>::linearizeOplus(); return; }
  double Jp[6], Ja[12];
  projectJac(static_cast<const VP*>(_vertices[0])->estimate().data(), static_cast<const VertexSBAPointXYZ*>(_vertices[1])->estimate().data(), Jp, Ja);
  for (int r = 0; r < 2; r++) { for (int c = 0; c < 6; c++) _jacobianOplusXi(r, c) = Ja[r * 6 + c]; for (int c = 0; c < 3; c++) _jacobianOplusXj(r, c) = Jp[r * 3 + c]; }
}
void EdgeObsPQ::linearizeOplus() {
  if (!analytic) { BaseBinaryEdge<2, V2, VertexSBAPointXYZ, VP>::linearizeOplus(); return; }
  double Jp[6], Ja[12];
  projectJac(static_cast<const VP*>(_vertices[1])->estimate().data(), static_cast<const VertexSBAPointXYZ*>(_vertices[0])->estimate().data(), Jp, Ja);
  for (int r = 0; r < 2; r++) { for (int c = 0; c < 3; c++) _jacobianOplusXi(r, c) = Jp[r * 3 + c]; for (int c = 0; c < 6; c++) _jacobianOplusXj(r, c) = Ja[r * 6 + c]; }
}
void EdgeUn::linearizeOplus() {
  if (!analytic) { BaseUnaryEdge<3, V3, VP>::linearizeOplus(); return; }
  for (int r = 0; r < 3; r++) for (int c = 0; c < 6; c++) _jacobianOplusXi(r, c) = (r == c) ? 1.0 : 0.0;
}
void EdgeTri::linearizeOplus() {
  if (!analytic) { BaseMultiEdge<3, V3>::linearizeOplus(); return; }
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 6; c++) { _jacobianOplus[0](r, c) = (r == c) ? -0.5 : 0.0; _jacobianOplus[1](r, c) = (r == c) ? -0.5 : 0.0; }
    for (int c = 0; c < 3; c++) _jacobianOplus[2](r, c) = (r == c) ? 1.0 : 0.0;
  }
}
void EdgeCurve::linearizeOplus() {
#pragma clang fp contract(off)
  if (!analytic) { BaseUnaryEdge<1, V1, VCurve>::linearizeOplus(); return; }
  const BaseVertex<3, V3>* v = static_cast<const BaseVertex<3, V3>*>(_vertices[0]);
  const double a = v->estimate()[0], b = v->estimate()[1], c = v->estimate()[2];
  const double ex = std::exp(a * x * x + b * x + c);
  _jacobianOplusXi(0, 0) = -ex * x * x;
  _jacobianOplusXi(0, 1) = -ex * x;
  _jacobianOplusXi(0, 2) = -ex;
}
void Edge2D::linearizeOplus() {
  if (!analytic) { BaseBinaryEdge<2, V2, VPoint2, VPoint2>::linearizeOplus(); return; }
  for (int r = 0; r < 2; r++) for (int c = 0; c < 2; c++) { _jacobianOplusXi(r, c) = (r == c) ? -1.0 : 0.0; _jacobianOplusXj(r, c) = (r == c) ? 1.0 : 0.0; }
}
void EdgeSE3Proj::linearizeOplus() {
  if (!analytic) { BaseBinaryEdge<2, V2, VertexSBAPointXYZ, VertexSE3Expmap>::linearizeOplus(); return; }
  const VertexSE3Expmap* v1 = static_cast<const VertexSE3Expmap*>(_vertices[1]);
  const VertexSBAPointXYZ* v2 = static_cast<const VertexSBAPointXYZ*>(_vertices[0]);
  V3 Xc = v1->estimate().map(v2->estimate());
  double Jpt[6], Jpose[12];
  se3Jac(v1->estimate(), Xc, Jpt, Jpose);
  for (int r = 0; r < 2; r++) { for (int c = 0; c < 3; c++) _jacobianOplusXi(r, c) = Jpt[r * 3 + c]; for (int c = 0; c < 6; c++) _jacobianOplusXj(r, c) = Jpose[r * 6 + c]; }
}
void EdgePtPrior::linearizeOplus() {
  if (!analytic) { BaseUnaryEdge<3, V3, VertexSBAPointXYZ>::linearizeOplus(); return; }
  for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) _jacobianOplusXi(r, c) = (r == c) ? 1.0 : 0.0;
}
void EdgeSE3OnlyPose::linearizeOplus() {
  if (!analytic) { BaseUnaryEdge<2, V2, VertexSE3Expmap>::linearizeOplus(); return; }
  const VertexSE3Expmap* v1 = static_cast<const VertexSE3Expmap*>(_vertices[0]);
  V3 Xc = v1->estimate().map(Xw);
  double Jpt[6], Jpose[12];
  se3Jac(v1->estimate(), Xc, Jpt, Jpose);
  for (int r = 0; r < 2; r++) for (int c = 0; c < 6; c++) _jacobianOplusXi(r, c) = Jpose[r * 6 + c];
}

// ---------------------------------------------------------------- problem description
struct VRec { int type, id; int fixed, marg; std::vector<double> est; };
struct ERec { int type; std::vector<int> vids; int level; int huber; double delta; std::vector<double> meas; int D; std::vector<double> info; };
struct Scen {
  std::string name;
  int kind = 0;          // 0 normal, 1 PoseOptimization-like rounds
  int alg = 0;           // 0 Levenberg, 1 Gauss-Newton
  int bs = 0;            // 0 BlockSolver_6_3, 1 BlockSolverX
  int ls = 1;            // 0 LinearSolverDense, 1 LinearSolverEigen
  double userLambda = 0; // setUserLambdaInit if > 0
  int iters = 10, level = 0, stop = 0, noinit = 0;
  int numjac = 0;        // 1: the test edges use the numeric Jacobian of the g2o base templates
  std::vector<int> removeEdges, removeVertices; int iters2 = 0;
  std::vector<VRec> V; std::vector<ERec> E;
};

static void writeHex(FILE* f, double v) { fprintf(f, " %a", v); }

static void writeScen(FILE* f, const Scen& s) {
  fprintf(f, "S %s %d %d %d %d", s.name.c_str(), s.kind, s.alg, s.bs, s.ls); writeHex(f, s.userLambda);
  fprintf(f, " %d %d %d %d %d %d\n", s.iters, s.level, s.stop, s.noinit, s.iters2, s.numjac);
  fprintf(f, "RE %zu", s.removeEdges.size()); for (int k : s.removeEdges) fprintf(f, " %d", k); fprintf(f, "\n");
  fprintf(f, "RV %zu", s.removeVertices.size()); for (int k : s.removeVertices) fprintf(f, " %d", k); fprintf(f, "\n");
  for (const VRec& v : s.V) {
    fprintf(f, "V %d %d %d %d %zu", v.type, v.id, v.fixed, v.marg, v.est.size());
    for (double x : v.est) writeHex(f, x);
    fprintf(f, "\n");
  }
  for (const ERec& e : s.E) {
    fprintf(f, "E %d %zu", e.type, e.vids.size());
    for (int id : e.vids) fprintf(f, " %d", id);
    fprintf(f, " %d %d", e.level, e.huber); writeHex(f, e.delta);
    fprintf(f, " %zu", e.meas.size()); for (double x : e.meas) writeHex(f, x);
    fprintf(f, " %d", e.D); for (double x : e.info) writeHex(f, x);
    fprintf(f, "\n");
  }
  fprintf(f, "X\n");
}

// ---------------------------------------------------------------- graph construction
struct Built { SparseOptimizer* opt; OptimizationAlgorithm* alg; std::vector<OptimizableGraph::Edge*> edges; bool* stopFlag; };

static void setInfo(OptimizableGraph::Edge* e, const ERec& r) {
  // column-major D x D into the edge's information matrix
  double* p = const_cast<double*>(e->informationData());
  for (int k = 0; k < r.D * r.D; k++) p[k] = r.info[k];
}

static Built build(const Scen& s) {
  Built b;
  b.opt = new SparseOptimizer();
  typedef BlockSolver<BlockSolverTraits<6, 3>> BS63;
  Solver* solver = 0;
  if (s.bs == 0) {
    BS63::LinearSolverType* ls = s.ls == 0 ? (BS63::LinearSolverType*)new LinearSolverDense<BS63::PoseMatrixType>()
                                           : (BS63::LinearSolverType*)new LinearSolverEigen<BS63::PoseMatrixType>();
    solver = new BS63(ls);
  } else {
    BlockSolverX::LinearSolverType* ls = s.ls == 0 ? (BlockSolverX::LinearSolverType*)new LinearSolverDense<BlockSolverX::PoseMatrixType>()
                                                   : (BlockSolverX::LinearSolverType*)new LinearSolverEigen<BlockSolverX::PoseMatrixType>();
    solver = new BlockSolverX(ls);
  }
  if (s.alg == 0) {
    OptimizationAlgorithmLevenberg* l = new OptimizationAlgorithmLevenberg(solver);
    if (s.userLambda > 0) l->setUserLambdaInit(s.userLambda);
    b.alg = l;
  } else {
    b.alg = new OptimizationAlgorithmGaussNewton(solver);
  }
  b.opt->setAlgorithm(b.alg);
  b.stopFlag = new bool(s.stop != 0);
  if (s.stop) b.opt->setForceStopFlag(b.stopFlag);
  for (const VRec& v : s.V) {
    OptimizableGraph::Vertex* ov = 0;
    if (v.type == 0) { VP* x = new VP(); V6 e; for (int k = 0; k < 6; k++) e[k] = v.est[k]; x->setEstimate(e); ov = x; }
    else if (v.type == 1) { VertexSBAPointXYZ* x = new VertexSBAPointXYZ(); x->setEstimate(V3(v.est[0], v.est[1], v.est[2])); ov = x; }
    else if (v.type == 2) { VCurve* x = new VCurve(); x->setEstimate(V3(v.est[0], v.est[1], v.est[2])); ov = x; }
    else if (v.type == 3) { VPoint2* x = new VPoint2(); x->setEstimate(V2(v.est[0], v.est[1])); ov = x; }
    else if (v.type == 5) { VCurveFix* x = new VCurveFix(); x->setEstimate(V3(v.est[0], v.est[1], v.est[2])); ov = x; }
    else if (v.type == 4) {
      VertexSE3Expmap* x = new VertexSE3Expmap();
      SE3Quat q;  // set the stored (already normalised) values directly
      Eigen::Quaterniond r; r.x() = v.est[0]; r.y() = v.est[1]; r.z() = v.est[2]; r.w() = v.est[3];
      q.setRotation(r); q.setTranslation(V3(v.est[4], v.est[5], v.est[6]));
      x->setEstimate(q); ov = x;
    }
    ov->setId(v.id); ov->setFixed(v.fixed != 0); ov->setMarginalized(v.marg != 0);
    b.opt->addVertex(ov);
  }
  for (const ERec& r : s.E) {
    OptimizableGraph::Edge* e = 0;
    if (r.type == 0) { EdgeObsPP* x = new EdgeObsPP(); x->setMeasurement(V2(r.meas[0], r.meas[1])); e = x; }
    else if (r.type == 1) { EdgeObsPQ* x = new EdgeObsPQ(); x->setMeasurement(V2(r.meas[0], r.meas[1])); e = x; }
    else if (r.type == 2) { EdgeUn* x = new EdgeUn(); x->setMeasurement(V3(r.meas[0], r.meas[1], r.meas[2])); e = x; }
    else if (r.type == 3) { EdgeTri* x = new EdgeTri(); x->setMeasurement(V3(r.meas[0], r.meas[1], r.meas[2])); e = x; }
    else if (r.type == 4) { EdgeCurve* x = new EdgeCurve(); x->x = r.meas[0]; x->y = r.meas[1]; e = x; }
    else if (r.type == 5) { Edge2D* x = new Edge2D(); x->setMeasurement(V2(r.meas[0], r.meas[1])); e = x; }
    else if (r.type == 6) { EdgeSE3Proj* x = new EdgeSE3Proj(); x->setMeasurement(V2(r.meas[0], r.meas[1])); e = x; }
    else if (r.type == 7) { EdgePtPrior* x = new EdgePtPrior(); x->setMeasurement(V3(r.meas[0], r.meas[1], r.meas[2])); e = x; }
    else if (r.type == 8) { EdgeSE3OnlyPose* x = new EdgeSE3OnlyPose(); x->setMeasurement(V2(r.meas[0], r.meas[1])); x->Xw = V3(r.meas[2], r.meas[3], r.meas[4]); e = x; }
    const bool an = s.numjac == 0;
    if (r.type == 0) static_cast<EdgeObsPP*>(e)->analytic = an;
    else if (r.type == 1) static_cast<EdgeObsPQ*>(e)->analytic = an;
    else if (r.type == 2) static_cast<EdgeUn*>(e)->analytic = an;
    else if (r.type == 3) static_cast<EdgeTri*>(e)->analytic = an;
    else if (r.type == 4) static_cast<EdgeCurve*>(e)->analytic = an;
    else if (r.type == 5) static_cast<Edge2D*>(e)->analytic = an;
    else if (r.type == 6) static_cast<EdgeSE3Proj*>(e)->analytic = an;
    else if (r.type == 7) static_cast<EdgePtPrior*>(e)->analytic = an;
    else if (r.type == 8) static_cast<EdgeSE3OnlyPose*>(e)->analytic = an;
    for (size_t k = 0; k < r.vids.size(); k++) e->setVertex(k, b.opt->vertex(r.vids[k]));
    setInfo(e, r);
    if (r.huber) { RobustKernelHuber* rk = new RobustKernelHuber(); rk->setDelta(r.delta); e->setRobustKernel(rk); }
    e->setLevel(r.level);
    b.opt->addEdge(e);
    b.edges.push_back(e);
  }
  return b;
}

static void dumpEstimates(FILE* f, const char* tag, SparseOptimizer* opt, const Scen& s, const std::vector<int>& removed) {
  for (const VRec& v : s.V) {
    bool gone = false;
    for (int r : removed) if (r == v.id) gone = true;
    if (gone) continue;
    OptimizableGraph::Vertex* ov = static_cast<OptimizableGraph::Vertex*>(opt->vertex(v.id));
    fprintf(f, "%s %d", tag, v.id);
    if (v.type == 0) { const V6& e = static_cast<VP*>(ov)->estimate(); for (int k = 0; k < 6; k++) writeHex(f, e[k]); }
    else if (v.type == 1) { const V3& e = static_cast<VertexSBAPointXYZ*>(ov)->estimate(); for (int k = 0; k < 3; k++) writeHex(f, e[k]); }
    else if (v.type == 2) { const V3& e = static_cast<VCurve*>(ov)->estimate(); for (int k = 0; k < 3; k++) writeHex(f, e[k]); }
    else if (v.type == 3) { const V2& e = static_cast<VPoint2*>(ov)->estimate(); for (int k = 0; k < 2; k++) writeHex(f, e[k]); }
    else if (v.type == 5) { const V3& e = static_cast<VCurveFix*>(ov)->estimate(); for (int k = 0; k < 3; k++) writeHex(f, e[k]); }
    else if (v.type == 4) {
      const SE3Quat& q = static_cast<VertexSE3Expmap*>(ov)->estimate();
      writeHex(f, q.rotation().x()); writeHex(f, q.rotation().y()); writeHex(f, q.rotation().z()); writeHex(f, q.rotation().w());
      for (int k = 0; k < 3; k++) writeHex(f, q.translation()[k]);
    }
    fprintf(f, "\n");
  }
}

static void dumpEdgeChi2(FILE* f, const char* tag, SparseOptimizer* opt, const std::vector<OptimizableGraph::Edge*>& edges) {
  // the active edges (their error is defined), identified by their index in the problem's edge list
  for (size_t k = 0; k < edges.size(); k++) {
    if (!edges[k]) continue;
    bool active = false;
    for (OptimizableGraph::Edge* a : opt->activeEdges()) if (a == edges[k]) { active = true; break; }
    if (active) { fprintf(f, "%s %zu", tag, k); writeHex(f, edges[k]->chi2()); fprintf(f, "\n"); }
  }
}

static void runScen(FILE* f, const Scen& s) {
  fprintf(f, "S %s\n", s.name.c_str());
  std::vector<int> none;
  if (s.kind == 0) {
    // ---- traced run: SparseOptimizer::optimize step by step
    {
      Built b = build(s);
      bool initOK = s.noinit ? false : b.opt->initializeOptimization(s.level);
      fprintf(f, "TI %d %zu %zu\n", initOK ? 1 : 0, b.opt->activeVertices().size(), b.opt->activeEdges().size());
      int ret;
      if (b.opt->indexMapping().size() == 0) ret = -1;
      else {
        bool ok = b.alg->init(false);
        int cj = 0;
        OptimizationAlgorithm::SolverResult result = OptimizationAlgorithm::OK;
        for (int i = 0; i < s.iters && !b.opt->terminate() && ok; i++) {
          result = b.alg->solve(i, false);
          ok = (result == OptimizationAlgorithm::OK);
          b.opt->computeActiveErrors();
          double chi = b.opt->activeRobustChi2();
          double lam = 0; int lit = 0;
          if (s.alg == 0) { OptimizationAlgorithmLevenberg* l = static_cast<OptimizationAlgorithmLevenberg*>(b.alg); lam = l->currentLambda(); lit = l->levenbergIteration(); }
          fprintf(f, "T %d %d", i, (int)result); writeHex(f, chi); writeHex(f, lam); fprintf(f, " %d\n", lit);
          // the solver's b (gradient of the last buildSystem) and x (step of the last trial)
          Solver* sv = static_cast<OptimizationAlgorithmWithHessian*>(b.alg)->solver();
          fprintf(f, "TB"); for (size_t k = 0; k < sv->vectorSize(); k++) writeHex(f, sv->b()[k]); fprintf(f, "\n");
          fprintf(f, "TX"); for (size_t k = 0; k < sv->vectorSize(); k++) writeHex(f, sv->x()[k]); fprintf(f, "\n");
          ++cj;
        }
        ret = (result == OptimizationAlgorithm::Fail) ? 0 : cj;
      }
      fprintf(f, "TR %d\n", ret);
      dumpEstimates(f, "TE", b.opt, s, none);
      delete b.opt;
    }
    // ---- plain run: SparseOptimizer::optimize
    {
      Built b = build(s);
      if (!s.noinit) b.opt->initializeOptimization(s.level);
      int ret = b.opt->optimize(s.iters);
      fprintf(f, "P %d\n", ret);
      dumpEstimates(f, "PE", b.opt, s, none);
      if (!s.noinit) {
        dumpEdgeChi2(f, "PC", b.opt, b.edges);
        b.opt->computeActiveErrors();
        fprintf(f, "PX"); writeHex(f, b.opt->activeChi2()); writeHex(f, b.opt->activeRobustChi2()); fprintf(f, "\n");
      }
      if (s.iters2 > 0) {
        for (int k : s.removeEdges) { bool r = b.opt->removeEdge(b.edges[k]); b.edges[k] = 0; fprintf(f, "QRE %d %d\n", k, r ? 1 : 0); }
        for (int id : s.removeVertices) {
          // edges of the vertex are deleted with it
          OptimizableGraph::Vertex* v = static_cast<OptimizableGraph::Vertex*>(b.opt->vertex(id));
          for (size_t k = 0; k < b.edges.size(); k++) {
            if (!b.edges[k]) continue;
            for (size_t j = 0; j < b.edges[k]->vertices().size(); j++) if (b.edges[k]->vertex(j) == v) { b.edges[k] = 0; break; }
          }
          bool r = b.opt->removeVertex(v);
          fprintf(f, "QRV %d %d\n", id, r ? 1 : 0);
        }
        int ret0 = b.opt->optimize(s.iters2);  // without re-initialisation (index mapping was cleared if a vertex had one)
        fprintf(f, "Q0 %d\n", ret0);
        bool ok = b.opt->initializeOptimization(s.level);
        fprintf(f, "QI %d %zu %zu\n", ok ? 1 : 0, b.opt->activeVertices().size(), b.opt->activeEdges().size());
        int ret2 = b.opt->optimize(s.iters2);
        fprintf(f, "Q %d\n", ret2);
        dumpEstimates(f, "QE", b.opt, s, s.removeVertices);
        dumpEdgeChi2(f, "QC", b.opt, b.edges);
      }
      delete b.opt;
    }
  } else {
    // ---- PoseOptimization-like rounds (Optimizer::PoseOptimization, monocular part)
    Built b = build(s);
    VertexSE3Expmap* vSE3 = static_cast<VertexSE3Expmap*>(b.opt->vertex(s.V[0].id));
    const SE3Quat initial = vSE3->estimate();
    const float chi2Mono[4] = {5.991, 5.991, 5.991, 5.991};
    const int its[4] = {10, 10, 10, 10};
    std::vector<bool> outlier(b.edges.size(), false);
    for (size_t it = 0; it < 4; it++) {
      vSE3->setEstimate(initial);
      b.opt->initializeOptimization(0);
      int ret = b.opt->optimize(its[it]);
      int nBad = 0;
      for (size_t i = 0; i < b.edges.size(); i++) {
        OptimizableGraph::Edge* e = b.edges[i];
        if (outlier[i]) e->computeError();
        const float chi2 = e->chi2();
        if (chi2 > chi2Mono[it]) { outlier[i] = true; e->setLevel(1); nBad++; }
        else { outlier[i] = false; e->setLevel(0); }
        if (it == 2) e->setRobustKernel(0);
      }
      fprintf(f, "R %zu %d %d\n", it, ret, nBad);
      dumpEstimates(f, "RE", b.opt, s, none);
      fprintf(f, "RO");
      for (size_t i = 0; i < outlier.size(); i++) fprintf(f, "%d", outlier[i] ? 1 : 0);
      fprintf(f, "\n");
      if (b.opt->edges().size() < 10) break;
    }
    delete b.opt;
  }
  fprintf(f, "END\n");
}

// ---------------------------------------------------------------- problem generators
static std::vector<double> info2(RNG& r) {
  double a = r.u(0.5, 2.0), b = r.u(0.5, 2.0), c = r.u(-0.3, 0.3);
  return {a, c, c, b};
}
static std::vector<double> info3(RNG& r, double scale) {
  double a = r.u(0.8, 1.2) * scale, b = r.u(0.8, 1.2) * scale, c = r.u(0.8, 1.2) * scale;
  double d = r.u(-0.1, 0.1) * scale, e = r.u(-0.1, 0.1) * scale, g = r.u(-0.1, 0.1) * scale;
  return {a, d, e, d, b, g, e, g, c};
}

// bundle adjustment with the additive pose (vtype 0) and library points (vtype 1)
static Scen genBA(const std::string& name, uint64_t seed, int NP, int NPT, bool marg, int alg, int bs, int ls, double userLambda, int iters) {
  Scen s; s.name = name; s.alg = alg; s.bs = bs; s.ls = ls; s.userLambda = userLambda; s.iters = iters;
  RNG r(seed);
  std::vector<V6> tp(NP), ip(NP); std::vector<V3> tpt(NPT), ipt(NPT);
  for (int i = 0; i < NP; i++) {
    for (int k = 0; k < 3; k++) tp[i][k] = (k == 0 ? 0.3 * i : 0) + r.u(-0.1, 0.1);
    for (int k = 3; k < 6; k++) tp[i][k] = r.u(-0.05, 0.05);
    ip[i] = tp[i];
    if (i > 0) for (int k = 0; k < 6; k++) ip[i][k] += r.u(-0.04, 0.04);
  }
  for (int j = 0; j < NPT; j++) {
    tpt[j] = V3(r.u(-2, 2) + 0.15 * NP, r.u(-1.5, 1.5), r.u(5, 9));
    ipt[j] = tpt[j] + V3(r.u(-.3, .3), r.u(-.3, .3), r.u(-.3, .3));
  }
  for (int i = 0; i < NP; i++) s.V.push_back({0, i, i == 0 ? 1 : 0, 0, std::vector<double>(ip[i].data(), ip[i].data() + 6)});
  for (int j = 0; j < NPT; j++) s.V.push_back({1, 1000 + j, (j == NPT - 1) ? 1 : 0, marg ? 1 : 0, std::vector<double>(ipt[j].data(), ipt[j].data() + 3)});
  // a point seen only by the fixed pose: its edge has all vertices fixed? (no: the point is free) -> keep;
  // the last point is fixed: its edges to free poses act like unary edges, to pose 0 they are all-fixed (inactive)
  for (int i = 0; i < NP; i++)
    for (int j = 0; j < NPT; j++) {
      if (r.next() < (NP > 12 ? 0.75 : 0.2)) continue;
      double o[2]; project(tp[i].data(), tpt[j].data(), o);
      V2 m(o[0] + r.u(-1, 1), o[1] + r.u(-1, 1));
      if (r.next() < 0.05) { m[0] += r.u(-30, 30); m[1] += r.u(-30, 30); }
      bool pq = ((i + j) & 1) == 1;
      int level = r.next() < 0.05 ? 1 : 0;
      ERec e; e.type = pq ? 1 : 0; e.vids = pq ? std::vector<int>{1000 + j, i} : std::vector<int>{i, 1000 + j};
      e.level = level; e.huber = r.next() < 0.8 ? 1 : 0; e.delta = std::sqrt(5.991);
      e.meas = {m[0], m[1]}; e.D = 2; e.info = info2(r);
      s.E.push_back(e);
    }
  for (int i = 1; i < NP; i++) {
    ERec e; e.type = 2; e.vids = {i}; e.level = 0; e.huber = (i & 1); e.delta = 0.3;
    e.meas = {tp[i][0] + r.u(-.02, .02), tp[i][1] + r.u(-.02, .02), tp[i][2] + r.u(-.02, .02)}; e.D = 3; e.info = info3(r, 100.0);
    s.E.push_back(e);
  }
  for (int i = 1; i + 1 < NP && i < 6; i++) {
    ERec e; e.type = 3; e.vids = (i & 1) ? std::vector<int>{i + 1, i, 1000 + i} : std::vector<int>{i, i + 1, 1000 + i}; e.level = 0; e.huber = (i == 2); e.delta = 1.0;
    e.meas = {tpt[i][0] - 0.5 * (tp[i][0] + tp[i + 1][0]), tpt[i][1] - 0.5 * (tp[i][1] + tp[i + 1][1]), tpt[i][2] - 0.5 * (tp[i][2] + tp[i + 1][2])};
    e.D = 3; e.info = info3(r, 10.0);
    s.E.push_back(e);
  }
  // priors on two points (unary edges on marginalized vertices)
  for (int j = 0; j < 2 && j < NPT; j++) {
    ERec e; e.type = 7; e.vids = {1000 + j}; e.level = 0; e.huber = j; e.delta = 0.5;
    e.meas = {tpt[j][0] + r.u(-.05, .05), tpt[j][1] + r.u(-.05, .05), tpt[j][2] + r.u(-.05, .05)}; e.D = 3; e.info = info3(r, 4.0);
    s.E.push_back(e);
  }
  return s;
}

// bundle adjustment with g2o::VertexSE3Expmap (vtype 4) and library points, EdgeSE3Proj (etype 6)
static Scen genSE3(const std::string& name, uint64_t seed, int NP, int NPT, int nFixed, int alg, int bs, int ls, double userLambda, int iters) {
  Scen s; s.name = name; s.alg = alg; s.bs = bs; s.ls = ls; s.userLambda = userLambda; s.iters = iters;
  RNG r(seed);
  std::vector<SE3Quat> tp(NP), ip(NP); std::vector<V3> tpt(NPT), ipt(NPT);
  for (int i = 0; i < NP; i++) {
    V6 u; for (int k = 0; k < 3; k++) u[k] = r.u(-0.1, 0.1);
    u[3] = -0.25 * i + r.u(-0.05, 0.05); u[4] = r.u(-0.05, 0.05); u[5] = r.u(-0.05, 0.05);
    tp[i] = SE3Quat::exp(u);
    V6 d; for (int k = 0; k < 6; k++) d[k] = i < nFixed ? 0.0 : r.u(-0.02, 0.02);
    ip[i] = SE3Quat::exp(d) * tp[i];
  }
  for (int j = 0; j < NPT; j++) {
    tpt[j] = V3(r.u(-2, 2) + 0.12 * NP, r.u(-1.5, 1.5), r.u(4, 8));
    ipt[j] = tpt[j] + V3(r.u(-.1, .1), r.u(-.1, .1), r.u(-.1, .1));
  }
  for (int i = 0; i < NP; i++) {
    const SE3Quat& q = ip[i];
    s.V.push_back({4, i, i < nFixed ? 1 : 0, 0, {q.rotation().x(), q.rotation().y(), q.rotation().z(), q.rotation().w(), q.translation()[0], q.translation()[1], q.translation()[2]}});
  }
  for (int j = 0; j < NPT; j++) s.V.push_back({1, NP + 10 + j, 0, 1, std::vector<double>(ipt[j].data(), ipt[j].data() + 3)});
  for (int j = 0; j < NPT; j++)
    for (int i = 0; i < NP; i++) {
      if (r.next() < 0.3) continue;
      V3 pc = tp[i].map(tpt[j]);
      V2 m(FX * pc[0] / pc[2] + CX + r.u(-1, 1), FY * pc[1] / pc[2] + CY + r.u(-1, 1));
      if (r.next() < 0.05) { m[0] += r.u(-25, 25); m[1] += r.u(-25, 25); }
      ERec e; e.type = 6; e.vids = {NP + 10 + j, i}; e.level = 0; e.huber = 1; e.delta = std::sqrt(5.991);
      double inv = 1.0 / (1.2 * 1.2); int oct = (int)(r.next() * 4); double is2 = 1.0; for (int k = 0; k < oct; k++) is2 *= inv;
      e.meas = {m[0], m[1]}; e.D = 2; e.info = {is2, 0, 0, is2};
      s.E.push_back(e);
    }
  return s;
}

static Scen genCurve(const std::string& name, uint64_t seed, int N, bool singular, int alg, int ls, int iters, bool fixC = false) {
  Scen s; s.name = name; s.alg = alg; s.bs = 1; s.ls = ls; s.iters = iters;
  RNG r(seed);
  const double a = 0.3, b = 0.6, c = 2.0;
  s.V.push_back({fixC ? 5 : 2, 0, 0, 0, {0.0, 0.0, fixC ? 2.0 : 0.0}});
  for (int i = 0; i < N; i++) {
    double x = singular ? 0.0 : r.u(0, 1);
    double y = std::exp(a * x * x + b * x + c) + r.u(-0.1, 0.1);
    if (r.next() < 0.1) y += r.u(-3, 3);
    ERec e; e.type = 4; e.vids = {0}; e.level = 0; e.huber = (i % 3 != 0); e.delta = 0.5;
    e.meas = {x, y}; e.D = 1; e.info = {r.u(0.5, 2.0)};
    s.E.push_back(e);
  }
  return s;
}

static Scen gen2D(const std::string& name, uint64_t seed, int N, int alg, int bs, int ls, int iters) {
  Scen s; s.name = name; s.alg = alg; s.bs = bs; s.ls = ls; s.iters = iters;
  RNG r(seed);
  std::vector<V2> tp(N);
  for (int i = 0; i < N; i++) tp[i] = V2(std::cos(0.2 * i) * (5 + 0.1 * i), std::sin(0.2 * i) * (5 + 0.1 * i));
  for (int i = 0; i < N; i++) s.V.push_back({3, 10 * i + 3, i == 0 ? 1 : 0, 0, {tp[i][0] + (i ? r.u(-.5, .5) : 0.0), tp[i][1] + (i ? r.u(-.5, .5) : 0.0)}});
  for (int i = 0; i < N; i++)
    for (int d = 1; d <= 3; d++) {
      int j = i + d; if (j >= N) continue;
      if (d == 3 && r.next() < 0.5) continue;
      V2 m = tp[j] - tp[i] + V2(r.u(-.05, .05), r.u(-.05, .05));
      if (r.next() < 0.05) m += V2(r.u(-2, 2), r.u(-2, 2));
      ERec e; e.type = 5; e.level = 0; e.huber = r.next() < 0.5; e.delta = 0.2;
      if (r.next() < 0.4) { e.vids = {10 * j + 3, 10 * i + 3}; m = -m; } else e.vids = {10 * i + 3, 10 * j + 3};
      e.meas = {m[0], m[1]}; e.D = 2; e.info = info2(r);
      s.E.push_back(e);
    }
  return s;
}

static Scen genPoseOnly(const std::string& name, uint64_t seed, int N) {
  Scen s; s.name = name; s.kind = 1; s.alg = 0; s.bs = 0; s.ls = 0; s.iters = 10;
  RNG r(seed);
  V6 u; for (int k = 0; k < 6; k++) u[k] = r.u(-0.1, 0.1);
  SE3Quat tp = SE3Quat::exp(u);
  V6 d; for (int k = 0; k < 6; k++) d[k] = r.u(-0.03, 0.03);
  SE3Quat ip = SE3Quat::exp(d) * tp;
  s.V.push_back({4, 0, 0, 0, {ip.rotation().x(), ip.rotation().y(), ip.rotation().z(), ip.rotation().w(), ip.translation()[0], ip.translation()[1], ip.translation()[2]}});
  for (int i = 0; i < N; i++) {
    V3 Xw(r.u(-3, 3), r.u(-2, 2), r.u(3, 10));
    V3 pc = tp.map(Xw);
    V2 m(FX * pc[0] / pc[2] + CX + r.u(-1.5, 1.5), FY * pc[1] / pc[2] + CY + r.u(-1.5, 1.5));
    if (r.next() < 0.15) { m[0] += r.u(-20, 20); m[1] += r.u(-20, 20); }
    ERec e; e.type = 8; e.vids = {0}; e.level = 0; e.huber = 1; e.delta = (double)(float)std::sqrt(5.991);
    double inv = 1.0 / (1.2 * 1.2); int oct = (int)(r.next() * 4); double is2 = 1.0; for (int k = 0; k < oct; k++) is2 *= inv;
    e.meas = {m[0], m[1], Xw[0], Xw[1], Xw[2]}; e.D = 2; e.info = {is2, 0, 0, is2};
    s.E.push_back(e);
  }
  return s;
}

// ---------------------------------------------------------------- micro checks (bit-exact)
// BaseEdge<D,E>::chi2() = _error.dot(information() * _error) of the real template, for the error
// dimensions ORB-SLAM3 uses; the landmark inverse of BlockSolver::solve (Dinv = D->inverse()) for
// the fixed Matrix3d (BlockSolver_6_3 / _7_3) and the dynamic MatrixXd (BlockSolverX).
template <int D>
class EdgeChi2Probe : public BaseUnaryEdge<D, Eigen::Matrix<double, D, 1>, VP> {
 public:
  bool read(std::istream&) { return false; }
  bool write(std::ostream&) const { return false; }
  void computeError() {}
};
template <int D>
static void microChi2(FILE* f, RNG& r, int n) {
  EdgeChi2Probe<D> e;
  for (int c = 0; c < n; c++) {
    Eigen::Matrix<double, D, D> B, O;
    for (int i = 0; i < D; i++) for (int j = 0; j < D; j++) B(i, j) = r.u(-1, 1);
    O = B.transpose() * B;
    for (int i = 0; i < D; i++) { O(i, i) += r.u(0.1, 2.0); for (int j = 0; j < i; j++) O(j, i) = O(i, j); }
    if (c % 4 == 0) { O.setZero(); for (int i = 0; i < D; i++) O(i, i) = r.u(0.2, 3.0); }
    double sc = std::pow(10.0, r.u(-3, 3));
    for (int i = 0; i < D; i++) e.error()[i] = r.u(-3, 3) * sc;
    e.setInformation(O);
    double chi = e.chi2();
    fprintf(f, "MC %d", D);
    for (int i = 0; i < D; i++) writeHex(f, e.error()[i]);
    for (int k = 0; k < D * D; k++) writeHex(f, O.data()[k]);
    writeHex(f, chi);
    fprintf(f, "\n");
  }
}
static void microInverse(FILE* f, RNG& r, int n) {
  for (int c = 0; c < n; c++) {
    // a point Hessian J^T J (+ lambda) from a few 2x3 projection Jacobians
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    int nobs = 1 + (int)(r.next() * 5);
    for (int o = 0; o < nobs; o++) {
      Eigen::Matrix<double, 2, 3> J;
      for (int i = 0; i < 2; i++) for (int j = 0; j < 3; j++) J(i, j) = r.u(-80, 80);
      H += J.transpose() * J;
    }
    for (int i = 0; i < 3; i++) H(i, i) += r.u(0, 1e-3) * H(i, i);
    if (c % 5 == 0) for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) H(i, j) = r.u(-5, 5);  // general
    Eigen::Matrix3d Fi = H.inverse();
    Eigen::MatrixXd Hx = H;
    Eigen::MatrixXd Xi = Hx.inverse();
    fprintf(f, "MI");
    for (int k = 0; k < 9; k++) writeHex(f, H.data()[k]);
    for (int k = 0; k < 9; k++) writeHex(f, Fi.data()[k]);
    for (int k = 0; k < 9; k++) writeHex(f, Xi.data()[k]);
    fprintf(f, "\n");
  }
}
static void microChecks(const std::string& out) {
  FILE* f = fopen((out + "/micro.txt").c_str(), "w");
  RNG r(1357911ULL);
  microChi2<1>(f, r, 200); microChi2<2>(f, r, 400); microChi2<3>(f, r, 400); microChi2<4>(f, r, 200);
  microChi2<6>(f, r, 200); microChi2<7>(f, r, 200); microChi2<9>(f, r, 200); microChi2<15>(f, r, 200);
  microInverse(f, r, 1000);
  fclose(f);
}

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: oracle <outdir>\n"); return 1; }
  std::string out = argv[1];
  std::vector<Scen> S;
  // marginalized BA, Schur complement, BlockSolver_6_3 (fixed 3x3 landmark inverse)
  S.push_back(genBA("ba_lm_eigen_63", 88172645463325252ULL, 6, 40, true, 0, 0, 1, 0, 10));
  S.push_back(genBA("ba_lm_dense_63", 88172645463325252ULL, 6, 40, true, 0, 0, 0, 0, 10));
  S.push_back(genBA("ba_gn_eigen_63", 88172645463325252ULL, 6, 40, true, 1, 0, 1, 0, 10));
  S.push_back(genBA("ba_gn_dense_63", 88172645463325252ULL, 6, 40, true, 1, 0, 0, 0, 10));
  S.push_back(genBA("ba_lm_eigen_63_ul", 1234567ULL, 6, 40, true, 0, 0, 1, 1e-3, 10));
  S.push_back(genBA("ba_lm_dense_63_ul100", 7654321ULL, 5, 30, true, 0, 0, 0, 100.0, 10));
  // BlockSolverX (dynamic blocks; the landmark inverse is PartialPivLU)
  S.push_back(genBA("ba_lm_dense_X_marg", 99991ULL, 6, 40, true, 0, 1, 0, 0, 10));
  S.push_back(genBA("ba_lm_eigen_X_marg", 99991ULL, 6, 40, true, 0, 1, 1, 0, 10));
  S.push_back(genBA("ba_lm_eigen_X_nomarg", 4242ULL, 5, 40, false, 0, 1, 1, 0, 10));
  S.push_back(genBA("ba_lm_dense_X_nomarg", 4242ULL, 5, 40, false, 0, 1, 0, 0, 10));
  // large: more than 160 scalar rows in the linear system (the port's former Accelerate sparse LDLT path)
  S.push_back(genBA("ba_lm_eigen_63_big", 31337ULL, 40, 150, true, 0, 0, 1, 0, 10));
  S.push_back(genBA("ba_lm_eigen_X_nomarg_big", 27182818ULL, 10, 60, false, 0, 1, 1, 0, 10));
  S.push_back(genBA("ba_lm_dense_63_big", 31337ULL, 40, 150, true, 0, 0, 0, 0, 10));
  // curve fit: unary edges of dimension 1, Huber on most, long runs end in Terminate
  S.push_back(genCurve("curve_lm_dense", 555ULL, 60, false, 0, 0, 50));
  S.push_back(genCurve("curve_lm_eigen", 556ULL, 60, false, 0, 1, 50));
  S.push_back(genCurve("curve_gn_eigen", 557ULL, 60, false, 1, 1, 20));
  // exactly singular H (x = 0: two zero columns): GN + sparse LDLT fails (optimize returns 0),
  // GN + dense LDLT (pivoted, isPositive true) continues, LM is regularised by lambda
  S.push_back(genCurve("curve_gn_eigen_singular", 558ULL, 20, true, 1, 1, 5));
  S.push_back(genCurve("curve_gn_dense_singular", 558ULL, 20, true, 1, 0, 5));
  S.push_back(genCurve("curve_lm_eigen_singular", 558ULL, 20, true, 0, 1, 8));
  // 2D point-to-point, transposed blocks (edges from the higher to the lower Hessian index)
  S.push_back(gen2D("p2d_lm_eigen_X", 777ULL, 30, 0, 1, 1, 30));
  S.push_back(gen2D("p2d_lm_dense_X", 777ULL, 30, 0, 1, 0, 30));
  S.push_back(gen2D("p2d_gn_eigen_X", 778ULL, 30, 1, 1, 1, 5));
  S.push_back(gen2D("p2d_lm_eigen_X_big", 779ULL, 90, 0, 1, 1, 20));
  // g2o::VertexSE3Expmap (library) + VertexSBAPointXYZ + EdgeSE3ProjectXYZ-like edge, 2 fixed poses
  {
    Scen s = genSE3("se3_lm_eigen_63", 2024ULL, 6, 50, 2, 0, 0, 1, 0, 10);
    s.iters2 = 10; for (size_t k = 3; k < s.E.size(); k += 17) s.removeEdges.push_back((int)k);
    s.removeVertices = {6 + 10 + 7};
    S.push_back(s);
  }
  S.push_back(genSE3("se3_lm_dense_X", 2025ULL, 5, 40, 2, 0, 1, 0, 0, 10));
  S.push_back(genSE3("se3_lm_eigen_63_ul", 2026ULL, 5, 40, 2, 0, 0, 1, 1e-5, 10));
  S.push_back(genSE3("se3_gn_dense_63", 2027ULL, 4, 30, 2, 1, 0, 0, 0, 6));
  // a vertex that modifies the update in the solver's vector (computeScale reads the modified x)
  S.push_back(genCurve("curve_lm_dense_fixc", 559ULL, 60, false, 0, 0, 50, true));
  S.push_back(genCurve("curve_lm_eigen_fixc", 560ULL, 60, false, 0, 1, 50, true));
  // force stop flag set before optimize; optimize without initializeOptimization
  { Scen s = genBA("stopflag", 5ULL, 4, 20, true, 0, 0, 1, 0, 10); s.stop = 1; S.push_back(s); }
  { Scen s = genBA("noinit", 6ULL, 4, 20, true, 0, 0, 1, 0, 10); s.noinit = 1; S.push_back(s); }
  // PoseOptimization-like rounds (unary EdgeSE3ProjectXYZOnlyPose-like edges, BlockSolver_6_3 + dense)
  S.push_back(genPoseOnly("poseopt_1", 31ULL, 80));
  S.push_back(genPoseOnly("poseopt_2", 32ULL, 150));
  S.push_back(genPoseOnly("poseopt_3", 33ULL, 25));

  // numeric-Jacobian variants (central differences with delta 1e-9 in the g2o templates)
  { Scen s = genBA("num_ba_lm_dense_63", 88172645463325252ULL, 6, 40, true, 0, 0, 0, 0, 10); s.numjac = 1; S.push_back(s); }
  { Scen s = genBA("num_ba_lm_eigen_X_marg", 99991ULL, 6, 40, true, 0, 1, 1, 0, 10); s.numjac = 1; S.push_back(s); }
  { Scen s = genCurve("num_curve_lm_dense", 555ULL, 60, false, 0, 0, 50); s.numjac = 1; S.push_back(s); }
  { Scen s = genCurve("num_curve_gn_eigen_singular", 558ULL, 20, true, 1, 1, 5); s.numjac = 1; S.push_back(s); }
  { Scen s = gen2D("num_p2d_lm_dense_X", 777ULL, 30, 0, 1, 0, 30); s.numjac = 1; S.push_back(s); }
  { Scen s = genSE3("num_se3_lm_eigen_63", 2024ULL, 6, 50, 2, 0, 0, 1, 0, 10); s.numjac = 1; S.push_back(s); }

  FILE* fp = fopen((out + "/problems.txt").c_str(), "w");
  FILE* fr = fopen((out + "/oracle_results.txt").c_str(), "w");
  if (!fp || !fr) { fprintf(stderr, "cannot write to %s\n", out.c_str()); return 1; }
  for (const Scen& s : S) { writeScen(fp, s); runScen(fr, s); }
  fclose(fp); fclose(fr);
  microChecks(out);
  printf("oracle: %zu problems written to %s\n", S.size(), out.c_str());
  return 0;
}
