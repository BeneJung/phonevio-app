// oracle.cpp: C++ reference for the "math" unit check of OrbSlamSwift (phonevio).
//
// Feeds fixed inputs through the ORIGINAL Eigen 3.4.0 / OpenCV / ORB-SLAM3 code, compiled with the flags of
// the app's ORB-SLAM3 build (clang -O3, arm64, C++14), and writes every input together with Eigen's result
// to a binary record file that scripts/oss_check/math/main.swift replays through EigenTypes.swift,
// DenseMatrix.swift, OrderedContainers.swift and CppSupport.swift.
//
// Inputs: seeded random matrices (std::mt19937_64, fixed seeds), edge cases (rotations of exactly and
// nearly 180 degrees, singular / indefinite / zero matrices, float->int conversion limits), and REAL data
// from the recordings in code/runs/<rec>: reference_tum.txt orientations, the camera matrices K of
// orbslam3.yaml, and IMU covariances / information matrices produced by ORB_SLAM3::IMU::Preintegrated
// (the library's own class) from the real imu0/data.csv samples with the recording's noise settings.
//
// Record format (little endian): int32 tag, int32 nIn, int32 nOut, nIn doubles, nOut doubles.
// Floats are stored as doubles (exact).
//
//   oracle <out.bin> <code/runs folder>
//
// Built by build.sh (same folder).
//
// This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the GNU
// General Public License, version 3 or later.

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include "ImuTypes.h"
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <random>
#include <set>
#include <map>
#include <limits>
#include <algorithm>

using namespace Eigen;
typedef std::vector<double> V;

enum Tag {
  T_QF_MAT = 1, T_QD_MAT, T_QF_OPS, T_QD_OPS, T_INV3F, T_INV3D, T_INV4F, T_INV4D, T_V3F, T_V3D,
  T_PRODD, T_PRODF, T_PRODD_FIX, T_PRODF_FIX, T_SQND, T_SQNF, T_LDLT, T_LLT, T_SVDD, T_SVDF,
  T_SAE, T_EIG4F, T_INVXD, T_INVXF, T_CPPINTF, T_CPPINTD, T_CVROUNDF, T_CVROUNDD, T_SET, T_MAP,
  T_SVDD_HQR
};

static FILE* F;
static long nrec = 0;
static void rec(int tag, const V& in, const V& out) {
  int32_t h[3] = {tag, (int32_t)in.size(), (int32_t)out.size()};
  fwrite(h, 4, 3, F);
  if (!in.empty()) fwrite(in.data(), 8, in.size(), F);
  if (!out.empty()) fwrite(out.data(), 8, out.size(), F);
  nrec++;
}
// column-major dump
template <class M> static void put(V& v, const M& m) {
  for (Index c = 0; c < m.cols(); c++) for (Index r = 0; r < m.rows(); r++) v.push_back((double)m(r, c));
}
// row-major dump (for 3x3 / 4x4 fixed inputs)
template <class M> static void putRM(V& v, const M& m) {
  for (Index r = 0; r < m.rows(); r++) for (Index c = 0; c < m.cols(); c++) v.push_back((double)m(r, c));
}

static std::mt19937_64 rng(20261203);
static double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static double N01() { return std::normal_distribution<double>(0.0, 1.0)(rng); }
template <class M> static void fillU(M& m, double a = -2, double b = 2) {
  for (Index c = 0; c < m.cols(); c++) for (Index r = 0; r < m.rows(); r++) m(r, c) = (typename M::Scalar)U(a, b);
}
static Quaterniond randQuat() {
  Quaterniond q(N01(), N01(), N01(), N01());
  q.normalize();
  return q;
}
static Vector3d randAxis() { Vector3d a(N01(), N01(), N01()); return a.normalized(); }

// ---------------------------------------------------------------- real data
struct Rec { std::string name; double fx, fy, cx, cy, ng, na, ngw, naw, freq; Matrix4f Tbc;
             std::vector<Quaterniond> tum; std::vector<double> imuT; std::vector<Vector3f> acc, gyr; };

static bool yamlNum(const std::string& txt, const std::string& key, double& v) {
  size_t p = txt.find("\n" + key + ":");
  if (p == std::string::npos) return false;
  v = atof(txt.c_str() + p + key.size() + 2);
  return true;
}
static std::vector<Rec> loadRecs(const std::string& runs) {
  const char* names[] = {"advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2",
                         "9559250e9a", "76f5cdbb01"};
  std::vector<Rec> out;
  for (const char* n : names) {
    Rec r; r.name = n;
    std::ifstream y(runs + "/" + n + "/orbslam3.yaml");
    if (!y) { fprintf(stderr, "missing %s\n", n); exit(1); }
    std::stringstream ss; ss << y.rdbuf(); std::string t = "\n" + ss.str();
    yamlNum(t, "Camera1.fx", r.fx); yamlNum(t, "Camera1.fy", r.fy); yamlNum(t, "Camera1.cx", r.cx); yamlNum(t, "Camera1.cy", r.cy);
    yamlNum(t, "IMU.NoiseGyro", r.ng); yamlNum(t, "IMU.NoiseAcc", r.na); yamlNum(t, "IMU.GyroWalk", r.ngw);
    yamlNum(t, "IMU.AccWalk", r.naw); yamlNum(t, "IMU.Frequency", r.freq);
    size_t p = t.find("IMU.T_b_c1"); p = t.find("data:", p); p = t.find("[", p);
    std::string d = t.substr(p + 1, t.find("]", p) - p - 1);
    for (char& ch : d) if (ch == ',' || ch == '\n') ch = ' ';
    std::stringstream ds(d);
    for (int i = 0; i < 16; i++) { float v; ds >> v; r.Tbc(i / 4, i % 4) = v; }
    std::ifstream tf(runs + "/" + n + "/euroc/reference_tum.txt");
    std::string line;
    while (tf && std::getline(tf, line)) {
      double ts, x, yy, z, qx, qy, qz, qw;
      if (sscanf(line.c_str(), "%lf %lf %lf %lf %lf %lf %lf %lf", &ts, &x, &yy, &z, &qx, &qy, &qz, &qw) == 8)
        r.tum.push_back(Quaterniond(qw, qx, qy, qz));
    }
    std::ifstream im(runs + "/" + n + "/euroc/mav0/imu0/data.csv");
    while (im && std::getline(im, line)) {
      if (line.empty() || line[0] == '#') continue;
      double ts, w[3], a[3];
      if (sscanf(line.c_str(), "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &ts, &w[0], &w[1], &w[2], &a[0], &a[1], &a[2]) == 7) {
        r.imuT.push_back(ts * 1e-9);
        r.gyr.push_back(Vector3f((float)w[0], (float)w[1], (float)w[2]));
        r.acc.push_back(Vector3f((float)a[0], (float)a[1], (float)a[2]));
      }
    }
    out.push_back(r);
  }
  return out;
}
// IMU::Preintegrated over samples [i0, i0+n) of a recording, with the noise of Tracking::newParameterLoader.
static Matrix<float, 15, 15> preintC(const Rec& r, size_t i0, size_t n) {
  const float sf = std::sqrt((float)r.freq);
  Sophus::SE3f Tbc(r.Tbc);
  ORB_SLAM3::IMU::Calib calib(Tbc, (float)r.ng * sf, (float)r.na * sf, (float)r.ngw / sf, (float)r.naw / sf);
  ORB_SLAM3::IMU::Bias b;
  ORB_SLAM3::IMU::Preintegrated pre(b, calib);
  for (size_t i = i0; i + 1 < r.imuT.size() && i < i0 + n; i++) {
    float dt = (float)(r.imuT[i + 1] - r.imuT[i]);
    pre.IntegrateNewMeasurement((r.acc[i] + r.acc[i + 1]) * 0.5f, (r.gyr[i] + r.gyr[i + 1]) * 0.5f, dt);
  }
  return pre.C;
}

// ---------------------------------------------------------------- quaternions, small fixed sizes
static void quatFromMat(const Matrix3d& R) {
  { V in; putRM(in, R); Quaterniond q(R); rec(T_QD_MAT, in, {q.x(), q.y(), q.z(), q.w()}); }
  { Matrix3f Rf = R.cast<float>(); V in; putRM(in, Rf); Quaternionf q(Rf); rec(T_QF_MAT, in, {q.x(), q.y(), q.z(), q.w()}); }
}
template <class Q, class V3, class M3> static void quatOps(int tag, const Q& a, const Q& b, const V3& v) {
  V in = {a.x(), a.y(), a.z(), a.w(), b.x(), b.y(), b.z(), b.w(), v.x(), v.y(), v.z()};
  V out;
  Q p = a * b; out.insert(out.end(), {p.x(), p.y(), p.z(), p.w()});
  V3 rv = a * v; out.insert(out.end(), {rv.x(), rv.y(), rv.z()});
  M3 R = a.toRotationMatrix(); putRM(out, R);
  Q nq = a.normalized(); out.insert(out.end(), {nq.x(), nq.y(), nq.z(), nq.w()});
  Q iq = a.inverse(); out.insert(out.end(), {iq.x(), iq.y(), iq.z(), iq.w()});
  out.push_back(a.squaredNorm()); out.push_back(a.norm());
  Q cq = a.conjugate(); out.insert(out.end(), {cq.x(), cq.y(), cq.z(), cq.w()});
  rec(tag, in, out);
}
static void quaternionTests(const std::vector<Rec>& recs) {
  // random rotations
  for (int i = 0; i < 3000; i++) quatFromMat(randQuat().toRotationMatrix());
  // near and exactly 180 degrees, random and axis-aligned axes (ties on the diagonal)
  const double eps[] = {0, 1e-12, 1e-9, 1e-7, 1e-5, 1e-3, 1e-1, 0.5};
  for (double e : eps) {
    for (int i = 0; i < 100; i++) quatFromMat(AngleAxisd(M_PI - e, randAxis()).toRotationMatrix());
    Vector3d axes[] = {Vector3d(1, 0, 0), Vector3d(0, 1, 0), Vector3d(0, 0, 1), Vector3d(1, 1, 0).normalized(),
                       Vector3d(0, 1, 1).normalized(), Vector3d(1, 0, 1).normalized(), Vector3d(1, 1, 1).normalized(),
                       Vector3d(-1, 1, 0).normalized(), Vector3d(1, -1, 1).normalized()};
    for (auto& a : axes) { quatFromMat(AngleAxisd(M_PI - e, a).toRotationMatrix()); quatFromMat(AngleAxisd(-(M_PI - e), a).toRotationMatrix()); }
  }
  // trace exactly / nearly 0 (angle 2pi/3), the branch boundary
  for (int i = 0; i < 200; i++) quatFromMat(AngleAxisd(2.0 * M_PI / 3.0 + (i % 5 - 2) * 1e-9, randAxis()).toRotationMatrix());
  // exact matrices: identity, axis permutations, diag(1,-1,-1) etc.
  { Matrix3d I = Matrix3d::Identity(); quatFromMat(I);
    Matrix3d D; D << 1, 0, 0, 0, -1, 0, 0, 0, -1; quatFromMat(D);
    D << -1, 0, 0, 0, 1, 0, 0, 0, -1; quatFromMat(D);
    D << -1, 0, 0, 0, -1, 0, 0, 0, 1; quatFromMat(D);
    D << 0, 1, 0, 0, 0, 1, 1, 0, 0; quatFromMat(D);
    D << 0, 0, 1, 1, 0, 0, 0, 1, 0; quatFromMat(D);
    D << 0, -1, 0, -1, 0, 0, 0, 0, -1; quatFromMat(D); }
  // non-orthogonal matrices (perturbed rotations), as from accumulated products
  for (int i = 0; i < 500; i++) { Matrix3d R = randQuat().toRotationMatrix(); Matrix3d P; fillU(P, -1e-4, 1e-4); quatFromMat(R + P); }
  // real orientations of the recordings, and relative rotations between nearby poses
  for (auto& r : recs) {
    for (size_t i = 0; i < r.tum.size(); i += 3) {
      Quaterniond q = r.tum[i].normalized();
      quatFromMat(q.toRotationMatrix());
      if (i + 5 < r.tum.size()) quatFromMat((q.inverse() * r.tum[i + 5].normalized()).toRotationMatrix());
    }
  }
  // quaternion operations: random unnormalised, normalised, real
  for (int i = 0; i < 3000; i++) {
    double s = (i % 3 == 0) ? 1.0 : U(0.3, 3.0);
    Quaterniond a = randQuat(), b = randQuat();
    a.coeffs() *= s;
    if (i % 4 == 0) b.coeffs() *= U(0.3, 3.0);
    Vector3d v(U(-10, 10), U(-10, 10), U(-10, 10));
    quatOps<Quaterniond, Vector3d, Matrix3d>(T_QD_OPS, a, b, v);
    Quaternionf af = a.cast<float>(), bf = b.cast<float>();
    quatOps<Quaternionf, Vector3f, Matrix3f>(T_QF_OPS, af, bf, v.cast<float>());
  }
  // zero quaternion (inverse / normalized of zero)
  { Quaterniond z(0, 0, 0, 0); quatOps<Quaterniond, Vector3d, Matrix3d>(T_QD_OPS, z, z, Vector3d(1, 2, 3));
    Quaternionf zf(0, 0, 0, 0); quatOps<Quaternionf, Vector3f, Matrix3f>(T_QF_OPS, zf, zf, Vector3f(1, 2, 3)); }
  for (auto& r : recs) {
    for (size_t i = 0; i + 7 < r.tum.size(); i += 4) {
      Quaterniond a = r.tum[i].normalized(), b = r.tum[i + 7].normalized();
      size_t k = std::min(r.acc.size() - 1, i * 3);
      Vector3d v = r.acc[k].cast<double>();
      quatOps<Quaterniond, Vector3d, Matrix3d>(T_QD_OPS, a.inverse(), b, v);
      quatOps<Quaternionf, Vector3f, Matrix3f>(T_QF_OPS, a.cast<float>(), b.cast<float>().inverse(), r.acc[k]);
    }
  }
}

template <class M> static void inv3(int tag, const M& m) { V in; putRM(in, m); V out; M r = m.inverse(); putRM(out, r); rec(tag, in, out); }
template <class M> static void inv4(int tag, const M& m) { V in; putRM(in, m); V out; M r = m.inverse(); putRM(out, r); rec(tag, in, out); }
static void smallTests(const std::vector<Rec>& recs) {
  for (int i = 0; i < 3000; i++) {
    Matrix3d m; fillU(m); inv3(T_INV3D, m); inv3(T_INV3F, Matrix3f(m.cast<float>()));
    Matrix4d m4; fillU(m4); inv4(T_INV4D, m4); inv4(T_INV4F, Matrix4f(m4.cast<float>()));
  }
  // near-singular
  for (int i = 0; i < 300; i++) {
    Matrix3d m; fillU(m); m.col(2) = m.col(0) * U(-2, 2) + m.col(1) * U(-2, 2) + Vector3d(U(-1, 1), U(-1, 1), U(-1, 1)) * 1e-7;
    inv3(T_INV3D, m); inv3(T_INV3F, Matrix3f(m.cast<float>()));
    Matrix4d m4; fillU(m4); m4.col(3) = m4.col(0) - m4.col(2) * U(-2, 2) + Vector4d::Constant(1e-8);
    inv4(T_INV4D, m4); inv4(T_INV4F, Matrix4f(m4.cast<float>()));
  }
  // exactly singular (inf / nan results)
  { Matrix3d m = Matrix3d::Zero(); m(0, 0) = 1; inv3(T_INV3D, m); inv3(T_INV3F, Matrix3f(m.cast<float>()));
    Matrix4d m4 = Matrix4d::Zero(); m4(1, 1) = 2; inv4(T_INV4D, m4); inv4(T_INV4F, Matrix4f(m4.cast<float>())); }
  // real: the camera matrices K and the SE3 matrices of the real poses (and Tbc)
  for (auto& r : recs) {
    Matrix3d K; K << r.fx, 0, r.cx, 0, r.fy, r.cy, 0, 0, 1;
    inv3(T_INV3D, K); inv3(T_INV3F, Matrix3f(K.cast<float>()));
    inv3(T_INV3D, Matrix3d(K.transpose())); inv3(T_INV3F, Matrix3f(K.cast<float>().transpose()));
    inv4(T_INV4F, r.Tbc); inv4(T_INV4D, Matrix4d(r.Tbc.cast<double>()));
    for (size_t i = 0; i < r.tum.size(); i += 7) {
      Matrix4d T = Matrix4d::Identity();
      T.block<3, 3>(0, 0) = r.tum[i].normalized().toRotationMatrix();
      T.block<3, 1>(0, 3) = Vector3d(U(-5, 5), U(-5, 5), U(-5, 5));
      inv4(T_INV4D, T); inv4(T_INV4F, Matrix4f(T.cast<float>()));
      inv3(T_INV3D, Matrix3d(T.block<3, 3>(0, 0))); inv3(T_INV3F, Matrix3f(T.block<3, 3>(0, 0).cast<float>()));
    }
  }
  // cross / dot / norm
  auto v3 = [](const Vector3d& a, const Vector3d& b) {
    { V in = {a.x(), a.y(), a.z(), b.x(), b.y(), b.z()}; Vector3d c = a.cross(b);
      rec(T_V3D, in, {c.x(), c.y(), c.z(), a.dot(b), a.norm(), a.squaredNorm()}); }
    { Vector3f af = a.cast<float>(), bf = b.cast<float>();
      V in = {af.x(), af.y(), af.z(), bf.x(), bf.y(), bf.z()}; Vector3f c = af.cross(bf);
      rec(T_V3F, in, {c.x(), c.y(), c.z(), af.dot(bf), af.norm(), af.squaredNorm()}); }
  };
  for (int i = 0; i < 5000; i++) { Vector3d a, b; fillU(a, -10, 10); fillU(b, -10, 10); if (i % 7 == 0) a *= 1e-6; v3(a, b); }
  for (auto& r : recs) for (size_t i = 0; i + 1 < r.acc.size(); i += 5) v3(r.acc[i].cast<double>(), r.gyr[i + 1].cast<double>());
}

// ---------------------------------------------------------------- dynamic and fixed products, norms
template <class T> static void prodDyn(int tag, int r, int d, int c) {
  typedef Matrix<T, Dynamic, Dynamic> M;
  M a(r, d), b(d, c); fillU(a); fillU(b);
  V in = {(double)r, (double)d, (double)c}; put(in, a); put(in, b);
  M p = a * b; V out; put(out, p);
  rec(tag, in, out);
}
template <class T, int R, int D, int C> static void prodFix(int tag) {
  Matrix<T, R, D> a; Matrix<T, D, C> b; fillU(a); fillU(b);
  V in = {(double)R, (double)D, (double)C}; put(in, a); put(in, b);
  Matrix<T, R, C> p = a * b; V out; put(out, p);
  rec(tag, in, out);
}
static void productTests(const std::vector<Rec>& recs) {
  // shapes used by ORB-SLAM3 (Marginalize, MLPnP, LocalMapping, G2oTypes) and a sweep across Eigen's kernels
  int shapes[][3] = {{6, 6, 6}, {9, 9, 9}, {15, 15, 15}, {2, 9, 2}, {9, 9, 2}, {24, 24, 24}, {3, 3, 3}, {7, 9, 7},
                     {2, 9, 9}, {9, 2, 9}, {3, 2, 2}, {30, 30, 30}, {12, 12, 12}, {9, 24, 9}, {24, 9, 24}, {1, 9, 1},
                     {9, 1, 9}, {12, 6, 12}, {6, 12, 6}, {18, 9, 18}, {45, 45, 45}, {9, 9, 15}, {15, 9, 9}, {16, 16, 16},
                     {17, 5, 3}, {4, 4, 4}, {5, 5, 5}, {8, 8, 8}, {10, 3, 1}, {1, 3, 10}, {2, 2, 2}, {1, 1, 1}};
  for (auto& s : shapes) for (int it = 0; it < 12; it++) { prodDyn<double>(T_PRODD, s[0], s[1], s[2]); prodDyn<float>(T_PRODF, s[0], s[1], s[2]); }
  for (int it = 0; it < 1500; it++) {
    int r = 1 + (int)(rng() % 40), d = 1 + (int)(rng() % 40), c = 1 + (int)(rng() % 40);
    prodDyn<double>(T_PRODD, r, d, c); prodDyn<float>(T_PRODF, r, d, c);
  }
  for (int it = 0; it < 20; it++) {
    prodFix<double, 9, 9, 9>(T_PRODD_FIX); prodFix<double, 15, 15, 15>(T_PRODD_FIX); prodFix<double, 2, 9, 9>(T_PRODD_FIX);
    prodFix<double, 9, 2, 9>(T_PRODD_FIX); prodFix<double, 9, 9, 2>(T_PRODD_FIX); prodFix<double, 24, 9, 24>(T_PRODD_FIX);
    prodFix<double, 9, 24, 9>(T_PRODD_FIX); prodFix<double, 3, 9, 9>(T_PRODD_FIX); prodFix<double, 9, 3, 9>(T_PRODD_FIX);
    prodFix<double, 6, 6, 6>(T_PRODD_FIX); prodFix<double, 9, 6, 6>(T_PRODD_FIX);
    prodFix<float, 9, 9, 9>(T_PRODF_FIX); prodFix<float, 15, 15, 15>(T_PRODF_FIX); prodFix<float, 9, 6, 6>(T_PRODF_FIX);
    prodFix<float, 9, 6, 9>(T_PRODF_FIX); prodFix<float, 9, 9, 6>(T_PRODF_FIX);
  }
  // norms
  for (int s = 1; s <= 40; s++) for (int it = 0; it < 40; it++) {
    VectorXd v(s); fillU(v); { V in; put(in, v); rec(T_SQND, in, {v.squaredNorm(), v.norm()}); }
    VectorXf f = v.cast<float>(); { V in; put(in, f); rec(T_SQNF, in, {f.squaredNorm(), f.norm()}); }
  }
  for (int s : {64, 100, 333}) { VectorXd v(s); fillU(v); V in; put(in, v); rec(T_SQND, in, {v.squaredNorm(), v.norm()});
    VectorXf f = v.cast<float>(); V in2; put(in2, f); rec(T_SQNF, in2, {f.squaredNorm(), f.norm()}); }
  // real: products of real IMU covariances
  for (auto& r : recs) for (size_t i0 = 0; i0 + 40 < r.imuT.size(); i0 += 400) {
    Matrix<float, 15, 15> C = preintC(r, i0, 20);
    MatrixXd Cd = C.cast<double>(), Ad(15, 15); fillU(Ad);
    { V in = {15, 15, 15}; put(in, Cd); put(in, Ad); MatrixXd p = Cd * Ad; V out; put(out, p); rec(T_PRODD, in, out); }
    MatrixXf Cf = C, Af = Ad.cast<float>();
    { V in = {15, 15, 15}; put(in, Cf); put(in, Af); MatrixXf p = Cf * Af; V out; put(out, p); rec(T_PRODF, in, out); }
  }
}

// ---------------------------------------------------------------- LDLT
static void ldltCase(const MatrixXd& h) {
  const int n = (int)h.rows();
  VectorXd b(n); fillU(b);
  MatrixXd b2(n, 2); fillU(b2);
  V in = {(double)n}; put(in, h); put(in, b); put(in, b2);
  LDLT<MatrixXd> l; l.compute(h);
  V out = {l.isPositive() ? 1.0 : 0.0, l.info() == Success ? 1.0 : 0.0};
  put(out, l.matrixLDLT());
  for (int i = 0; i < n; i++) out.push_back(l.transpositionsP().indices()(i));
  // as g2o's LinearSolverDense: xvec (a Map onto a double array) = solve(bvec (a Map))
  std::vector<double> xs(n), bs(b.data(), b.data() + n);
  Map<VectorXd> xvec(xs.data(), n); Map<const VectorXd> bvec(bs.data(), n);
  xvec = l.solve(bvec);
  for (int i = 0; i < n; i++) out.push_back(xs[i]);
  MatrixXd x2 = l.solve(b2); put(out, x2);
  rec(T_LDLT, in, out);
}
static MatrixXd sym(const MatrixXd& m) { MatrixXd h = m; for (Index i = 0; i < h.rows(); i++) for (Index j = 0; j < i; j++) h(j, i) = h(i, j); return h; }
static void ldltTests(const std::vector<Rec>& recs) {
  int sizes[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 15, 16, 17, 18, 24, 25, 30, 33, 40};
  for (int s : sizes) for (int it = 0; it < 40; it++) {
    MatrixXd a(s, s); fillU(a);
    MatrixXd h;
    switch (it % 6) {
      case 0: h = a.transpose() * a + MatrixXd::Identity(s, s); break;                         // SPD
      case 1: h = a + a.transpose(); break;                                                     // indefinite
      case 2: { MatrixXd b(s, std::max(1, s - 2)); fillU(b); h = b * b.transpose(); } break;    // PSD, singular
      case 3: h = -(a.transpose() * a + MatrixXd::Identity(s, s)); break;                       // negative definite
      case 4: { VectorXd d(s); fillU(d, 1e-6, 1e6); h = a.transpose() * a * 1e-3; h.diagonal() += d; } break;  // badly scaled SPD
      default: { MatrixXd b(s, s); fillU(b); h = b.transpose() * b; for (int k = 0; k < s; k += 3) { h.row(k).setZero(); h.col(k).setZero(); } } break;  // zero pivots
    }
    ldltCase(sym(h));
  }
  // zero matrix, zero diagonal, 1x1 cases
  for (int s : {1, 2, 5, 9}) { ldltCase(MatrixXd::Zero(s, s)); MatrixXd h = MatrixXd::Zero(s, s); if (s > 1) { h(1, 0) = 1; h(0, 1) = 1; } ldltCase(h); }
  { MatrixXd h(1, 1); h << -3; ldltCase(h); h << 0; ldltCase(h); h << 2; ldltCase(h); }
  // real: IMU information matrices (inverse of the preintegration covariance, as EdgeInertial) and covariances
  for (auto& r : recs) for (size_t i0 = 0; i0 + 120 < r.imuT.size(); i0 += 250) {
    Matrix<float, 15, 15> C = preintC(r, i0, (i0 / 250) % 2 ? 10 : 100);
    Matrix<double, 9, 9> Info = C.block<9, 9>(0, 0).cast<double>().inverse();
    Info = (Info + Info.transpose()) / 2;
    ldltCase(MatrixXd(Info));
    ldltCase(MatrixXd(C.cast<double>()));
    // a pose-like Hessian: J^T Info J with a random 9x6 Jacobian
    MatrixXd J(9, 6); fillU(J);
    ldltCase(sym(MatrixXd(J.transpose() * Info * J)));
  }
}

// ---------------------------------------------------------------- SVD, eigen, inverse
template <class SVD> static void svdOut(V& out, const SVD& svd, bool u, bool v) {
  put(out, svd.singularValues());
  if (u) put(out, svd.matrixU());
  if (v) put(out, svd.matrixV());
}
// mode: 0 full U+V, 1 thin U+V, 2 full V only
static void svdD(const MatrixXd& a, int mode) {
  V in = {(double)a.rows(), (double)a.cols(), (double)mode}; put(in, a);
  V out;
  if (mode == 0) { JacobiSVD<MatrixXd> s(a, ComputeFullU | ComputeFullV); svdOut(out, s, true, true); }
  else if (mode == 1) { JacobiSVD<MatrixXd> s(a, ComputeThinU | ComputeThinV); svdOut(out, s, true, true); }
  else { JacobiSVD<MatrixXd> s(a, ComputeFullV); svdOut(out, s, false, true); }
  rec(T_SVDD, in, out);
}
static void svdF(const MatrixXf& a, int mode) {
  V in = {(double)a.rows(), (double)a.cols(), (double)mode}; put(in, a);
  V out;
  if (a.rows() == 3 && a.cols() == 3 && mode == 0) { JacobiSVD<Matrix3f> s(Matrix3f(a), ComputeFullU | ComputeFullV); svdOut(out, s, true, true); }
  else if (a.rows() == 4 && a.cols() == 4 && mode == 2) { JacobiSVD<Matrix4f> s(Matrix4f(a), ComputeFullV); svdOut(out, s, false, true); }
  else if (mode == 0) { JacobiSVD<MatrixXf> s(a, ComputeFullU | ComputeFullV); svdOut(out, s, true, true); }
  else if (mode == 1) { JacobiSVD<MatrixXf> s(a, ComputeThinU | ComputeThinV); svdOut(out, s, true, true); }
  else { JacobiSVD<MatrixXf> s(a, ComputeFullV); svdOut(out, s, false, true); }
  rec(T_SVDF, in, out);
}
static void saeCase(const MatrixXd& a) {
  V in = {(double)a.rows()}; put(in, a);
  V out;
  const int n = (int)a.rows();
  if (n == 3) { SelfAdjointEigenSolver<Matrix3d> es{Matrix3d(a)}; put(out, es.eigenvalues()); put(out, es.eigenvectors()); }
  else if (n == 9) { SelfAdjointEigenSolver<Matrix<double, 9, 9>> es{Matrix<double, 9, 9>(a)}; put(out, es.eigenvalues()); put(out, es.eigenvectors()); }
  else if (n == 15) { SelfAdjointEigenSolver<Matrix<double, 15, 15>> es{Matrix<double, 15, 15>(a)}; put(out, es.eigenvalues()); put(out, es.eigenvectors()); }
  else { SelfAdjointEigenSolver<MatrixXd> es(a); put(out, es.eigenvalues()); put(out, es.eigenvectors()); }
  rec(T_SAE, in, out);
}
static void decompTests(const std::vector<Rec>& recs) {
  // SVD shapes of the call sites: Marginalize (thin, square b x b), MLPnP (AtPA 9x9 / 12x12 full V, 3x3 full U V),
  // TwoViewReconstruction (2N x 9 / N x 9 float full V, 3x3 float), GeometricTools::Triangulate (4x4 float, V)
  for (int it = 0; it < 150; it++) {
    for (int s : {3, 6, 9, 12, 15}) { MatrixXd a(s, s); fillU(a); svdD(a, it % 3 == 2 ? 2 : it % 2); }
    { MatrixXd a(7, 4); fillU(a); svdD(a, it % 3); MatrixXd b(4, 7); fillU(b); svdD(b, it % 3); }
    { MatrixXd A(16, 9); fillU(A); MatrixXd AtA = A.transpose() * A; svdD(AtA, 2); }
    { MatrixXf a(3, 3); fillU(a); svdF(a, 0); MatrixXf b(4, 4); fillU(b); svdF(b, 2); }
    { int N = 8 + it % 40; MatrixXf A(2 * N, 9); fillU(A); svdF(A, 2); MatrixXf B(N, 9); fillU(B); svdF(B, it % 2 ? 2 : 1); }
    { MatrixXf a(6, 6); fillU(a); svdF(a, it % 3); }
  }
  // rank-deficient SVDs (null space): an essential-like 3x3 and a rank-8 9-column DLT matrix
  for (int it = 0; it < 100; it++) {
    Matrix3d R = randQuat().toRotationMatrix(); Vector3d t = randAxis();
    Matrix3d tx; tx << 0, -t.z(), t.y(), t.z(), 0, -t.x(), -t.y(), t.x(), 0;
    Matrix3d E = tx * R;
    svdF(MatrixXf(E.cast<float>()), 0); svdD(MatrixXd(E), 0);
    MatrixXf A(20, 9); fillU(A); VectorXf nvec(9); fillU(nvec); nvec.normalize();
    A = A - (A * nvec) * nvec.transpose();
    svdF(A, 2);
  }
  // real: Marginalize-like SVDs of real IMU information blocks
  for (auto& r : recs) for (size_t i0 = 0; i0 + 120 < r.imuT.size(); i0 += 500) {
    Matrix<float, 15, 15> C = preintC(r, i0, 50);
    MatrixXd Info = C.block<9, 9>(0, 0).cast<double>().inverse();
    Info = (Info + Info.transpose()) / 2;
    svdD(Info, 1); svdD(MatrixXd(Info.block(3, 3, 6, 6)), 1);
    svdF(MatrixXf(C.block<3, 3>(0, 0)), 0);
  }
  // MLPnP's nullspaces: JacobiSVD<MatrixXd, HouseholderQRPreconditioner>(f^T, ComputeFullV) of bearing vectors
  // f = normalized(K^-1 [u v 1]) of the real cameras over the image, plus special directions
  auto hqr = [](const Vector3d& f) {
    Eigen::JacobiSVD<Eigen::MatrixXd, Eigen::HouseholderQRPreconditioner> svd_f(f.transpose(), Eigen::ComputeFullV);
    V in = {f.x(), f.y(), f.z()}; V out; put(out, svd_f.matrixV()); rec(T_SVDD_HQR, in, out);
  };
  for (auto& r : recs) {
    Matrix3d K; K << r.fx, 0, r.cx, 0, r.fy, r.cy, 0, 0, 1;
    Matrix3d Ki = K.inverse();
    for (int u = 0; u <= 860; u += 20) for (int v = 0; v <= 480; v += 20) hqr((Ki * Vector3d(u + U(0, 1), v + U(0, 1), 1)).normalized());
  }
  { Vector3d sp[] = {Vector3d(0, 0, 1), Vector3d(0, 0, -1), Vector3d(1, 0, 0), Vector3d(-1, 0, 0), Vector3d(0, 1, 0),
                     Vector3d(1e-200, 0, 1), Vector3d(-1, 2, 3).normalized(), Vector3d(1, 1, 1), Vector3d(0, 3, 4), Vector3d(-0.0, 0.6, -0.8)};
    for (auto& f : sp) hqr(f); }
  for (int it = 0; it < 2000; it++) hqr(Vector3d(N01(), N01(), N01()).normalized());
  // SelfAdjointEigenSolver: 3x3 (MLPnP), 9x9 (EdgeInertial), 15x15 (ConstraintPoseImu), dynamic
  for (int it = 0; it < 200; it++) {
    for (int s : {3, 9, 15, 6}) { MatrixXd a(s, s); fillU(a); saeCase(MatrixXd(a + a.transpose())); }
    MatrixXd p(3, 30); fillU(p); p.row(2) *= 1e-3; saeCase(MatrixXd(p * p.transpose()));
  }
  for (auto& r : recs) for (size_t i0 = 0; i0 + 120 < r.imuT.size(); i0 += 300) {
    Matrix<float, 15, 15> C = preintC(r, i0, (i0 / 300) % 2 ? 10 : 100);
    Matrix<double, 9, 9> Info = C.block<9, 9>(0, 0).cast<double>().inverse();
    Info = (Info + Info.transpose()) / 2;
    saeCase(MatrixXd(Info));
    Matrix<double, 15, 15> H = C.cast<double>().inverse(); H = (H + H) / 2;
    saeCase(MatrixXd(H));
    // the 9x9 inverse itself (Matrix<double,9,9>::inverse, PartialPivLU) and the dynamic one
    { Matrix<double, 9, 9> c9 = C.block<9, 9>(0, 0).cast<double>(); Matrix<double, 9, 9> i9 = c9.inverse();
      V in = {9}; put(in, c9); V out; put(out, i9); out.push_back(c9.determinant()); rec(T_INVXD, in, out); }
  }
  // EigenSolver<Matrix4f> on Sim3Solver's symmetric N
  for (int it = 0; it < 500; it++) {
    Matrix3f M; fillU(M);
    if (it % 2 == 0) { Matrix3f R = randQuat().cast<float>().toRotationMatrix(); Matrix3f P; fillU(P, 0, 1); P = P * P.transpose() + Matrix3f::Identity(); M = R.transpose() * P * U(0.5, 2); }
    Matrix4f N;
    float N11 = M(0,0)+M(1,1)+M(2,2), N12 = M(1,2)-M(2,1), N13 = M(2,0)-M(0,2), N14 = M(0,1)-M(1,0);
    float N22 = M(0,0)-M(1,1)-M(2,2), N23 = M(0,1)+M(1,0), N24 = M(2,0)+M(0,2), N33 = -M(0,0)+M(1,1)-M(2,2);
    float N34 = M(1,2)+M(2,1), N44 = -M(0,0)-M(1,1)+M(2,2);
    N << N11, N12, N13, N14, N12, N22, N23, N24, N13, N23, N33, N34, N14, N24, N34, N44;
    EigenSolver<Matrix4f> es; es.compute(N);
    V in; put(in, N);
    V out; Vector4f er = es.eigenvalues().real(), ei = es.eigenvalues().imag(); put(out, er); put(out, ei);
    Matrix4f ev = es.eigenvectors().real(); put(out, ev);
    rec(T_EIG4F, in, out);
  }
  // dynamic inverse and determinant
  for (int it = 0; it < 300; it++) for (int s : {2, 3, 5, 6, 9, 12, 15}) {
    MatrixXd a(s, s); fillU(a);
    { V in = {(double)s}; put(in, a); V out; MatrixXd i = a.inverse(); put(out, i); out.push_back(a.determinant()); rec(T_INVXD, in, out); }
    MatrixXf af = a.cast<float>();
    { V in = {(double)s}; put(in, af); V out; MatrixXf i = af.inverse(); put(out, i); out.push_back(af.determinant()); rec(T_INVXF, in, out); }
  }
}

// ---------------------------------------------------------------- float -> int, cvRound
static volatile float vf; static volatile double vd;
static void convTests() {
  std::vector<double> xs = {0, -0.0, 0.5, -0.5, 1.5, -1.5, 2.5, -2.5, 0.49999997, 0.50000006, 1e-30, -1e-30, 3.999999,
                            123456.5, -123456.5, 8388607.5, 8388608.5, 16777217, 2147483520.0, 2147483647.0, 2147483648.0,
                            2147483649.0, -2147483648.0, -2147483649.0, -2147483904.0, 3e9, -3e9, 1e20, -1e20,
                            std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
                            std::numeric_limits<double>::quiet_NaN(), 4503599627370497.0, 2147483647.4, 2147483647.5,
                            -2147483648.4, -2147483648.5, -2147483648.6};
  for (int i = 0; i < 4000; i++) xs.push_back(U(-2000, 2000));
  for (int i = 0; i < 2000; i++) xs.push_back(std::floor(U(-1e6, 1e6)) + 0.5);
  for (int i = 0; i < 500; i++) xs.push_back(U(-5e9, 5e9));
  for (double x : xs) {
    vd = x; vf = (float)x;
    float f = vf; double d = vd;
    rec(T_CPPINTF, {(double)f}, {(double)(int)f});
    rec(T_CPPINTD, {d}, {(double)(int)d});
    rec(T_CVROUNDF, {(double)f}, {(double)cvRound(f)});
    rec(T_CVROUNDD, {d}, {(double)cvRound(d)});
  }
}

// ---------------------------------------------------------------- std::set / std::map
// ops: 0 insert(k) -> inserted, 1 erase(k) -> erased, 2 count(k), 3 lower_bound(k) -> index, 4 clear,
//      map only: 5 m[k] = v, 6 m[k] += v (operator[] inserts 0), 7 find(k) -> value or NaN
static void containerTests() {
  for (int seq = 0; seq < 40; seq++) {
    int range = seq % 4 == 0 ? 20 : (seq % 4 == 1 ? 200 : (seq % 4 == 2 ? 5000 : 100000));
    int nops = 4000;
    { std::set<int> s; V in, out;
      for (int i = 0; i < nops; i++) {
        int op = (int)(rng() % 100); int k = (int)(rng() % range);
        if (seq % 5 == 0 && i < nops / 2) k = i;  // increasing ids, as KeyFrame / MapPoint ids arrive
        op = op < 45 ? 0 : op < 75 ? 1 : op < 88 ? 2 : op < 99 ? 3 : 4;
        in.push_back(op); in.push_back(k);
        double r = 0;
        if (op == 0) r = s.insert(k).second; else if (op == 1) r = (double)s.erase(k); else if (op == 2) r = (double)s.count(k);
        else if (op == 3) r = (double)std::distance(s.begin(), s.lower_bound(k)); else s.clear();
        out.push_back(r);
        if (i % 500 == 499 || i == nops - 1) { out.push_back((double)s.size()); for (int e : s) out.push_back(e); }
      }
      rec(T_SET, in, out); }
    { std::map<int, double> m; V in, out;
      for (int i = 0; i < nops; i++) {
        int op = (int)(rng() % 100); int k = (int)(rng() % range); double v = (double)(int)(rng() % 1000);
        op = op < 30 ? 5 : op < 50 ? 6 : op < 70 ? 1 : op < 85 ? 7 : op < 92 ? 2 : op < 99 ? 3 : 4;
        in.push_back(op); in.push_back(k); in.push_back(v);
        double r = 0;
        if (op == 5) m[k] = v; else if (op == 6) m[k] += v; else if (op == 1) r = (double)m.erase(k);
        else if (op == 7) { auto it = m.find(k); r = it == m.end() ? std::nan("") : it->second; }
        else if (op == 2) r = (double)m.count(k); else if (op == 3) r = (double)std::distance(m.begin(), m.lower_bound(k));
        else m.clear();
        out.push_back(r);
        if (i % 500 == 499 || i == nops - 1) { out.push_back((double)m.size()); for (auto& kv : m) { out.push_back(kv.first); out.push_back(kv.second); } }
      }
      rec(T_MAP, in, out); }
  }
}

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "usage: oracle <out.bin> <code/runs folder>\n"); return 1; }
  F = fopen(argv[1], "wb");
  if (!F) { perror("open"); return 1; }
  std::vector<Rec> recs = loadRecs(argv[2]);
  for (auto& r : recs) fprintf(stderr, "%s: %zu poses, %zu imu samples, K fx %.4f\n", r.name.c_str(), r.tum.size(), r.imuT.size(), r.fx);
  quaternionTests(recs);
  smallTests(recs);
  productTests(recs);
  ldltTests(recs);
  decompTests(recs);
  convTests();
  containerTests();
  fclose(F);
  fprintf(stderr, "%ld records\n", nrec);
  return 0;
}
