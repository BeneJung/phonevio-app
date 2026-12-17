//
//  oracle.cpp  (scripts/oss_check/lie)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "lie".
//
//  C++ oracle: runs the ORIGINAL code of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3,
//  linked against ~/.orbslam3-upstream/build/macos/liborbslam3.a and compiled with the library's flags)
//  on real and seeded random inputs and writes every input and output, bit for bit, to a binary file
//  that main.swift (lie_check) reads and recomputes with OrbSlamSwift:
//    - Sophus (header-only, as ORB-SLAM3 instantiates it) for float and double: SO3 exp / log /
//      constructors / product / inverse / point action / matrix / hat / cast, SE3 constructors /
//      product / inverse / point action / matrix / matrix3x4 / log / cast, RxSO3 constructors /
//      product (incl. the saturation branch) / inverse / point action / scale / rotationMatrix /
//      so3 / cast, Sim3f constructors / product / inverse / point action and ORBmatcher's
//      SE3f(Scw.rotationMatrix(), Scw.translation()/Scw.scale()).
//    - g2o (Thirdparty/g2o/g2o/types/se3quat.h, sim3.h): SE3Quat constructors / product / inverse /
//      map / log / exp / to_homogeneous_matrix, Sim3 exp-constructor (all four branches) / log (all
//      four branches) / inverse / map / product / matrix constructor.
//    - Converter (library code): toSE3Quat(SE3f), toSophus(cv::Mat), toSophus(g2o::Sim3),
//      toMatrix3f / toVector3f on MLPnP's convertTo(CV_32F) matrices.
//    - GeometricTools (library code): ComputeF12 on real KeyFrame objects (default constructor,
//      SetPose, Pinhole camera) and Triangulate.
//  Real data: the keyframe and frame trajectories (kf_*.txt / f_*.txt, C++ runs), the IMU gyro
//  samples (euroc/mav0/imu0/data.csv), the cameras and IMU.T_b_c1 of the recordings' orbslam3.yaml.
//  Synthetic data (seeded std::mt19937_64): random rotations of every angle class (0, < 1e-10,
//  around Sophus' epsilons, around g2o's 1e-5 thresholds, near and at pi, > pi), random scales.
//
//  build:  scripts/oss_check/lie/build.sh <OrbSlamSwift folder> <out dir>
//  run:    lie_oracle <code/runs folder> <cases.bin> [seed] [n random per op]
//  File format: a sequence of records; each record = int32 op code, then the op's inputs and outputs
//  as raw little-endian float / double / int32 in the order written below (main.swift reads the same).
//
//  This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
//  GNU General Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <random>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <iostream>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include "sophus/se3.hpp"
#include "sophus/sim3.hpp"
#include "Thirdparty/g2o/g2o/types/se3quat.h"
#include "Thirdparty/g2o/g2o/types/sim3.h"
#include "Converter.h"
#include "GeometricTools.h"
#include "KeyFrame.h"
#include "CameraModels/Pinhole.h"

using namespace ORB_SLAM3;

// op codes (shared with main.swift); Sophus ops: code + 0 for float, + 1 for double
enum Op : int32_t {
    SO3_EXP = 10, SO3_LOG = 12, SO3_MAT = 14, SO3_OPS = 16, SE3_OPS = 18, SE3_RT = 20,
    RXSO3_OPS = 22, RXSO3_SR = 24, SIM3F_OPS = 26,
    G_SE3Q_OPS = 40, G_SE3Q_R = 41, G_SE3Q_EXP = 42, G_SIM3_UPD = 43, G_SIM3_OPS = 44, G_SIM3_R = 45,
    C_TOSE3QUAT = 60, C_TOSOPHUS_MAT = 61, C_TOSOPHUS_SIM3 = 62, C_TOMAT3F = 63,
    GT_F12 = 80, GT_TRI = 81,
};

static FILE* gOut = nullptr;
static long gRecords = 0;
static void wf(float v) { fwrite(&v, 4, 1, gOut); }
static void wd(double v) { fwrite(&v, 8, 1, gOut); }
static void wi(int32_t v) { fwrite(&v, 4, 1, gOut); }
static void ws(float v) { wf(v); }
static void ws(double v) { wd(v); }
static void op(int32_t c) { wi(c); gRecords++; }
template <class S> static void wq(const Eigen::Quaternion<S>& q) { ws(q.x()); ws(q.y()); ws(q.z()); ws(q.w()); }
template <class S> static void wv3(const Eigen::Matrix<S, 3, 1>& v) { ws(v(0)); ws(v(1)); ws(v(2)); }
template <class Derived> static void wm(const Eigen::MatrixBase<Derived>& m) {  // row-major
    for (int r = 0; r < m.rows(); r++) for (int c = 0; c < m.cols(); c++) ws(m(r, c));
}

static std::mt19937_64 rng;
static double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static double N01() { return std::normal_distribution<double>(0, 1)(rng); }
static Eigen::Vector3d randAxis() {
    Eigen::Vector3d v(N01(), N01(), N01());
    return v / v.norm();
}
/// Angle classes: zero, tiny (< 1e-10, Sophus double epsilon), around 1e-10, around 1e-5 (Sophus float
/// epsilon, g2o's thresholds), small, generic, near pi, pi, above pi.
static double randAngle() {
    static const double cls[] = {0, 1e-13, 3e-11, 9.9e-11, 1.01e-10, 1e-8, 3e-6, 9.99e-6, 1.001e-5, 4.47e-3,
                                 4.48e-3, 1e-3, 0.05, 0.3, 1.0, 2.0, 3.0, M_PI - 1e-3, M_PI - 1e-6, M_PI - 1e-9,
                                 M_PI, M_PI + 1e-7, 3.5, 5.0, 6.2};
    int k = std::uniform_int_distribution<int>(0, 2 * 25 - 1)(rng);
    if (k >= 25) return U(0, 2 * M_PI);  // half of the cases uniform
    double a = cls[k];
    return a * (1 + U(-1e-3, 1e-3));
}
static Eigen::Vector3d randOmega() { return randAngle() * randAxis(); }
/// Unit quaternion of an angle-class rotation (sign of w random).
static Eigen::Quaterniond randQuat() {
    Eigen::Vector3d w = randOmega();
    double th = w.norm();
    Eigen::Quaterniond q;
    if (th == 0) q = Eigen::Quaterniond(1, 0, 0, 0);
    else { Eigen::Vector3d a = w / th; q = Eigen::Quaterniond(std::cos(th / 2), std::sin(th / 2) * a.x(), std::sin(th / 2) * a.y(), std::sin(th / 2) * a.z()); }
    if (U(0, 1) < 0.25) q.coeffs() *= -1;
    return q;
}
/// A quaternion that is not quite unit (as the C++ hands over from arithmetic), length 1 +- 1e-3.
static Eigen::Quaterniond rawQuat() {
    Eigen::Quaterniond q = randQuat();
    double f = U(0, 1) < 0.5 ? 1.0 : 1 + U(-1e-3, 1e-3);
    if (U(0, 1) < 0.1) f = U(0.3, 3);
    q.coeffs() *= f;
    return q;
}
static Eigen::Vector3d randVec(double s = 3) { return Eigen::Vector3d(U(-s, s), U(-s, s), U(-s, s)); }

// MARK: - real data

struct Rec { std::string name; std::vector<Eigen::Quaterniond> q; std::vector<Eigen::Vector3d> t;  // Twc
             std::vector<Eigen::Vector3d> dtheta; float fx = 0, fy = 0, cx = 0, cy = 0; int w = 0, h = 0;
             std::vector<float> Tbc; std::vector<Eigen::Quaterniond> fq; std::vector<Eigen::Vector3d> ft; };

static void readTraj(const std::string& path, std::vector<Eigen::Quaterniond>& qs, std::vector<Eigen::Vector3d>& ts) {
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        double tsv, tx, ty, tz, qx, qy, qz, qw;
        if (ss >> tsv >> tx >> ty >> tz >> qx >> qy >> qz >> qw) {
            qs.push_back(Eigen::Quaterniond(qw, qx, qy, qz));
            ts.push_back(Eigen::Vector3d(tx, ty, tz));
        }
    }
}

static Rec readRec(const std::string& runs, const std::string& name) {
    Rec r; r.name = name;
    std::string d = runs + "/" + name + "/";
    readTraj(d + "kf_inertial.txt", r.q, r.t);
    if (r.q.empty()) readTraj(d + "kf_mono.txt", r.q, r.t);
    readTraj(d + "f_inertial.txt", r.fq, r.ft);
    if (r.fq.empty()) readTraj(d + "f_mono.txt", r.fq, r.ft);
    std::ifstream y(d + "orbslam3.yaml");
    std::string all((std::istreambuf_iterator<char>(y)), std::istreambuf_iterator<char>());
    auto num = [&](const std::string& key) -> double {
        size_t p = all.find(key + ":");
        if (p == std::string::npos) return 0;
        return std::atof(all.c_str() + p + key.size() + 1);
    };
    r.fx = (float)num("Camera1.fx"); r.fy = (float)num("Camera1.fy"); r.cx = (float)num("Camera1.cx"); r.cy = (float)num("Camera1.cy");
    r.w = (int)num("Camera.width"); r.h = (int)num("Camera.height");
    size_t p = all.find("IMU.T_b_c1");
    if (p != std::string::npos) {
        p = all.find("data:", p);
        p = all.find('[', p) + 1;
        const char* s = all.c_str() + p;
        for (int i = 0; i < 16; i++) {
            char* e; float v = std::strtof(s, &e); r.Tbc.push_back(v); s = e;
            while (*s == ',' || *s == ' ' || *s == '\n' || *s == '\r') s++;
        }
    }
    // gyro increments w * dt of the first 400 IMU samples
    std::ifstream imu(d + "euroc/mav0/imu0/data.csv");
    std::string line; double tprev = -1;
    while (std::getline(imu, line) && r.dtheta.size() < 400) {
        if (line.empty() || line[0] == '#') continue;
        double v[7]; char c; std::istringstream ss(line);
        ss >> v[0]; for (int i = 1; i < 7; i++) ss >> c >> v[i];
        double tt = v[0] * 1e-9;
        if (tprev >= 0) r.dtheta.push_back(Eigen::Vector3d(v[1], v[2], v[3]) * (tt - tprev));
        tprev = tt;
    }
    return r;
}

// MARK: - Sophus

template <class S> struct Other { typedef double T; };
template <> struct Other<double> { typedef float T; };

template <class S> static void so3Exp(const Eigen::Matrix<S, 3, 1>& w) {
    op(SO3_EXP + (sizeof(S) == 8)); wv3(w);
    S theta;
    Sophus::SO3<S> R = Sophus::SO3<S>::expAndTheta(w, &theta);
    wq(R.unit_quaternion()); ws(theta);
}
template <class S> static void so3Log(const Eigen::Quaternion<S>& q) {
    op(SO3_LOG + (sizeof(S) == 8)); wq(q);
    Sophus::SO3<S> R(q);
    auto lt = R.logAndTheta();
    wq(R.unit_quaternion()); wv3(Eigen::Matrix<S, 3, 1>(lt.tangent)); ws(lt.theta);
}
template <class S> static void so3Mat(const Eigen::Matrix<S, 3, 3>& M) {
    op(SO3_MAT + (sizeof(S) == 8)); wm(M);
    Sophus::SO3<S> R(M);
    wq(R.unit_quaternion()); wm(R.matrix());
}
template <class S> static void so3Ops(const Eigen::Quaternion<S>& qa, const Eigen::Quaternion<S>& qb, const Eigen::Matrix<S, 3, 1>& p) {
    typedef typename Other<S>::T O;
    op(SO3_OPS + (sizeof(S) == 8)); wq(qa); wq(qb); wv3(p);
    Sophus::SO3<S> a(qa), b(qb);
    wq((a * b).unit_quaternion());
    wq(a.inverse().unit_quaternion());
    Eigen::Matrix<S, 3, 1> ap = a * p; wv3(ap);
    wm(a.matrix());
    Sophus::SO3<O> ac = a.template cast<O>();
    wq(ac.unit_quaternion());
    wm(Sophus::SO3<S>::hat(p));
    wm((a * b).matrix());                    // KeyFrame::GetRightRotation-like (so3 * so3).matrix()
    wq((a.inverse() * b).unit_quaternion()); // LocalMapping/LoopClosing Rcor = so3().inverse() * so3()
}
template <class S> static void se3Ops(const Eigen::Quaternion<S>& qa, const Eigen::Matrix<S, 3, 1>& ta,
                                      const Eigen::Quaternion<S>& qb, const Eigen::Matrix<S, 3, 1>& tb, const Eigen::Matrix<S, 3, 1>& p) {
    typedef typename Other<S>::T O;
    op(SE3_OPS + (sizeof(S) == 8)); wq(qa); wv3(ta); wq(qb); wv3(tb); wv3(p);
    Sophus::SE3<S> a(qa, ta), b(qb, tb);
    Sophus::SE3<S> ab = a * b; wq(ab.unit_quaternion()); wv3(Eigen::Matrix<S, 3, 1>(ab.translation()));
    Sophus::SE3<S> ai = a.inverse(); wq(ai.unit_quaternion()); wv3(Eigen::Matrix<S, 3, 1>(ai.translation()));
    Eigen::Matrix<S, 3, 1> ap = a * p; wv3(ap);
    wm(a.matrix());
    wm(a.matrix3x4());
    Eigen::Matrix<S, 6, 1> l = a.log(); for (int i = 0; i < 6; i++) ws(l(i));
    Sophus::SE3<O> ac = a.template cast<O>(); wq(ac.unit_quaternion()); wv3(Eigen::Matrix<O, 3, 1>(ac.translation()));
    Sophus::SE3<S> aib = a * b.inverse(); wq(aib.unit_quaternion()); wv3(Eigen::Matrix<S, 3, 1>(aib.translation()));
    wm(a.rotationMatrix());
}
template <class S> static void se3Rt(const Eigen::Matrix<S, 3, 3>& R, const Eigen::Matrix<S, 3, 1>& t) {
    op(SE3_RT + (sizeof(S) == 8)); wm(R); wv3(t);
    Sophus::SE3<S> a(R, t);
    wq(a.unit_quaternion()); wv3(Eigen::Matrix<S, 3, 1>(a.translation()));
    Eigen::Matrix<S, 4, 4> T = Eigen::Matrix<S, 4, 4>::Identity();
    T.template block<3, 3>(0, 0) = R; T.template block<3, 1>(0, 3) = t;
    Sophus::SE3<S> b(T);
    wq(b.unit_quaternion()); wv3(Eigen::Matrix<S, 3, 1>(b.translation()));
}
/// RxSO3's product saturates a tiny scale to epsilon, and the RxSO3(quaternion) constructor then
/// checks squaredNorm() >= epsilon, which the rounding of the saturation can miss (Sophus aborts). Such
/// inputs are skipped (the same test in Eigen arithmetic as RxSO3Base::operator*).
template <class S> static bool rxProductOk(const Eigen::Quaternion<S>& qa, const Eigen::Quaternion<S>& qb) {
    Eigen::Quaternion<S> r = qa * qb;
    if (r.squaredNorm() < Sophus::Constants<S>::epsilon()) {
        r.normalize();
        r.coeffs() *= std::sqrt(Sophus::Constants<S>::epsilon());
        return r.squaredNorm() >= Sophus::Constants<S>::epsilon();
    }
    return true;
}
static long gSkippedSaturation = 0, gSaturated = 0;
template <class S> static void rxso3Ops(const Eigen::Quaternion<S>& qa, const Eigen::Quaternion<S>& qb, const Eigen::Matrix<S, 3, 1>& p) {
    typedef typename Other<S>::T O;
    if (!rxProductOk(qa, qb)) { gSkippedSaturation++; return; }
    if ((qa * qb).squaredNorm() < Sophus::Constants<S>::epsilon()) gSaturated++;
    op(RXSO3_OPS + (sizeof(S) == 8)); wq(qa); wq(qb); wv3(p);
    Sophus::RxSO3<S> a(qa), b(qb);
    wq((a * b).quaternion());
    wq(a.inverse().quaternion());
    Eigen::Matrix<S, 3, 1> ap = a * p; wv3(ap);
    ws(a.scale());
    wm(a.rotationMatrix());
    wq(a.so3().unit_quaternion());
    // cast: RxSO3<O>(quaternion().cast<O>()) checks the scale against O's epsilon (aborts below it)
    Eigen::Quaternion<O> qc = a.quaternion().template cast<O>();
    bool castOk = qc.squaredNorm() >= Sophus::Constants<O>::epsilon();
    wi(castOk ? 1 : 0);
    if (castOk) wq(a.template cast<O>().quaternion());
}
template <class S> static void rxso3Sr(S scale, const Eigen::Matrix<S, 3, 3>& R) {
    op(RXSO3_SR + (sizeof(S) == 8)); ws(scale); wm(R);
    Sophus::RxSO3<S> a(scale, R);
    wq(a.quaternion());
}
static void sim3fOps(const Eigen::Quaternionf& qa, const Eigen::Vector3f& ta, const Eigen::Quaternionf& qb, const Eigen::Vector3f& tb, const Eigen::Vector3f& p) {
    if (!rxProductOk(qa, qb)) { gSkippedSaturation++; return; }
    op(SIM3F_OPS); wq(qa); wv3(ta); wq(qb); wv3(tb); wv3(p);
    Sophus::Sim3f a(qa, ta), b(qb, tb);
    Sophus::Sim3f ab = a * b; wq(ab.rxso3().quaternion()); wv3(Eigen::Vector3f(ab.translation()));
    Sophus::Sim3f ai = a.inverse(); wq(ai.rxso3().quaternion()); wv3(Eigen::Vector3f(ai.translation()));
    Eigen::Vector3f ap = a * p; wv3(ap);
    wf(a.scale());
    wm(a.rotationMatrix());
    // ORBmatcher: Sophus::SE3f Tcw = Sophus::SE3f(Scw.rotationMatrix(), Scw.translation()/Scw.scale());
    Sophus::SE3f Tcw = Sophus::SE3f(a.rotationMatrix(), a.translation() / a.scale());
    wq(Tcw.unit_quaternion()); wv3(Eigen::Vector3f(Tcw.translation()));
}

// MARK: - g2o

static void wSE3Q(const g2o::SE3Quat& a) { wq(a.rotation()); wv3(a.translation()); }
static void wSim3(const g2o::Sim3& a) { wq(a.rotation()); wv3(a.translation()); wd(a.scale()); }

static void gSe3qOps(const Eigen::Quaterniond& qa, const Eigen::Vector3d& ta, const Eigen::Quaterniond& qb, const Eigen::Vector3d& tb, const Eigen::Vector3d& v) {
    op(G_SE3Q_OPS); wq(qa); wv3(ta); wq(qb); wv3(tb); wv3(v);
    g2o::SE3Quat a(qa, ta), b(qb, tb);
    wSE3Q(a);
    wSE3Q(a * b);
    wSE3Q(a.inverse());
    wv3(a.map(v));
    wv3(Eigen::Vector3d(a * v));
    g2o::Vector6d l = a.log(); for (int i = 0; i < 6; i++) wd(l(i));
    wm(a.to_homogeneous_matrix());
}
static void gSe3qR(const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    op(G_SE3Q_R); wm(R); wv3(t);
    wSE3Q(g2o::SE3Quat(R, t));
}
static void gSe3qExp(const g2o::Vector6d& u) {
    op(G_SE3Q_EXP); for (int i = 0; i < 6; i++) wd(u(i));
    wSE3Q(g2o::SE3Quat::exp(u));
}
static void gSim3Upd(const g2o::Vector7d& u) {
    op(G_SIM3_UPD); for (int i = 0; i < 7; i++) wd(u(i));
    wSim3(g2o::Sim3(u));
}
static void gSim3Ops(const Eigen::Quaterniond& qa, const Eigen::Vector3d& ta, double sa, const Eigen::Quaterniond& qb, const Eigen::Vector3d& tb, double sb, const Eigen::Vector3d& v) {
    op(G_SIM3_OPS); wq(qa); wv3(ta); wd(sa); wq(qb); wv3(tb); wd(sb); wv3(v);
    g2o::Sim3 a(qa, ta, sa), b(qb, tb, sb);
    wSim3(a * b);
    wSim3(a.inverse());
    wv3(a.map(v));
    g2o::Vector7d l = a.log(); for (int i = 0; i < 7; i++) wd(l(i));
}
static void gSim3R(const Eigen::Matrix3d& R, const Eigen::Vector3d& t, double s) {
    op(G_SIM3_R); wm(R); wv3(t); wd(s);
    wSim3(g2o::Sim3(R, t, s));
}

// MARK: - Converter

static void cToSE3Quat(const Eigen::Quaternionf& q, const Eigen::Vector3f& t) {
    op(C_TOSE3QUAT); wq(q); wv3(t);
    Sophus::SE3f T(q, t);
    wSE3Q(Converter::toSE3Quat(T));
}
static void cToSophusMat(const float* T16) {
    op(C_TOSOPHUS_MAT); for (int i = 0; i < 16; i++) wf(T16[i]);
    cv::Mat T(4, 4, CV_32F);
    for (int i = 0; i < 16; i++) T.at<float>(i / 4, i % 4) = T16[i];
    Sophus::SE3f s = Converter::toSophus(T);
    wq(s.unit_quaternion()); wv3(Eigen::Vector3f(s.translation()));
}
static void cToSophusSim3(const g2o::Sim3& S) {
    op(C_TOSOPHUS_SIM3); wSim3(S);
    Sophus::Sim3f s = Converter::toSophus(S);
    wq(s.rxso3().quaternion()); wv3(Eigen::Vector3f(s.translation()));
}
static void cToMat3f(const double* R9, const double* t3) {
    op(C_TOMAT3F); for (int i = 0; i < 9; i++) wd(R9[i]); for (int i = 0; i < 3; i++) wd(t3[i]);
    double mRi[3][3]; double mti[3];
    for (int i = 0; i < 9; i++) mRi[i / 3][i % 3] = R9[i];
    for (int i = 0; i < 3; i++) mti[i] = t3[i];
    // as in MLPnPsolver::iterate / Refine
    cv::Mat Rcw(3, 3, CV_64F, mRi);
    cv::Mat tcw(3, 1, CV_64F, mti);
    Rcw.convertTo(Rcw, CV_32F);
    tcw.convertTo(tcw, CV_32F);
    wm(Converter::toMatrix3f(Rcw));
    wv3(Converter::toVector3f(tcw));
}

// MARK: - GeometricTools

static void gtF12(const Eigen::Quaternionf& q1, const Eigen::Vector3f& t1, const float* K1, const Eigen::Quaternionf& q2, const Eigen::Vector3f& t2, const float* K2) {
    op(GT_F12); wq(q1); wv3(t1); for (int i = 0; i < 4; i++) wf(K1[i]); wq(q2); wv3(t2); for (int i = 0; i < 4; i++) wf(K2[i]);
    KeyFrame* pKF1 = new KeyFrame();
    KeyFrame* pKF2 = new KeyFrame();
    pKF1->SetPose(Sophus::SE3f(q1, t1));
    pKF2->SetPose(Sophus::SE3f(q2, t2));
    pKF1->mpCamera = new Pinhole(std::vector<float>{K1[0], K1[1], K1[2], K1[3]});
    pKF2->mpCamera = new Pinhole(std::vector<float>{K2[0], K2[1], K2[2], K2[3]});
    Eigen::Matrix3f F = GeometricTools::ComputeF12(pKF1, pKF2);
    wm(F);
    // the objects are leaked on purpose (KeyFrame's destructor is not meant for this use)
}
static long gTriFalse = 0;
static void gtTri(Eigen::Vector3f x1, Eigen::Vector3f x2, Eigen::Matrix<float, 3, 4> T1, Eigen::Matrix<float, 3, 4> T2) {
    op(GT_TRI); wv3(x1); wv3(x2); wm(T1); wm(T2);
    Eigen::Vector3f x3D(0, 0, 0);
    bool ok = GeometricTools::Triangulate(x1, x2, T1, T2, x3D);
    if (!ok) gTriFalse++;
    wi(ok ? 1 : 0); wv3(x3D);
}

/// Projects / unprojects through the original Pinhole camera, as LocalMapping::CreateNewMapPoints does
/// (xn = pCamera->unprojectEig(kp.pt)).
static Eigen::Vector3f unprojectPx(const Rec& r, double u, double v) {
    static Pinhole* cam = nullptr; static const Rec* cr = nullptr;
    if (cr != &r) { cam = new Pinhole(std::vector<float>{r.fx, r.fy, r.cx, r.cy}); cr = &r; }
    return cam->unprojectEig(cv::Point2f((float)u, (float)v));
}

int main(int argc, char** argv) {
    if (argc < 3) { fprintf(stderr, "usage: lie_oracle <code/runs> <cases.bin> [seed] [n]\n"); return 2; }
    std::string runs = argv[1];
    gOut = fopen(argv[2], "wb");
    if (!gOut) { perror("open"); return 2; }
    uint64_t seed = argc > 3 ? std::strtoull(argv[3], nullptr, 10) : 20261203ULL;
    int n = argc > 4 ? std::atoi(argv[4]) : 1000;
    rng.seed(seed);

    const char* recNames[] = {"advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2", "9559250e9a", "76f5cdbb01"};
    std::vector<Rec> recs;
    long nPoses = 0, nGyro = 0;
    for (auto nm : recNames) { recs.push_back(readRec(runs, nm)); nPoses += recs.back().q.size() + recs.back().fq.size(); nGyro += recs.back().dtheta.size(); }
    fprintf(stderr, "real data: %zu recordings, %ld poses, %ld gyro increments\n", recs.size(), nPoses, nGyro);

    // ---------------- Sophus, synthetic ----------------
    for (int i = 0; i < n; i++) {
        Eigen::Vector3d w = randOmega();
        so3Exp<float>(w.cast<float>()); so3Exp<double>(w);
        Eigen::Quaterniond q = rawQuat();
        so3Log<float>(q.cast<float>()); so3Log<double>(q);
        Eigen::Quaterniond qu = randQuat();
        Eigen::Quaternionf quf(qu.cast<float>()); quf.normalize();
        so3Mat<float>(quf.toRotationMatrix()); so3Mat<double>(qu.normalized().toRotationMatrix());
        Eigen::Quaterniond qa = rawQuat(), qb = rawQuat();
        Eigen::Vector3d p = randVec(), ta = randVec(), tb = randVec();
        so3Ops<float>(qa.cast<float>(), qb.cast<float>(), p.cast<float>()); so3Ops<double>(qa, qb, p);
        se3Ops<float>(qa.cast<float>(), ta.cast<float>(), qb.cast<float>(), tb.cast<float>(), p.cast<float>());
        se3Ops<double>(qa, ta, qb, tb, p);
        se3Rt<float>(quf.toRotationMatrix(), ta.cast<float>()); se3Rt<double>(qu.normalized().toRotationMatrix(), ta);
        // RxSO3 / Sim3: scale classes incl. tiny products (saturation, scale < 1e-5 for float)
        double sa = std::exp(U(-3, 3)), sb = std::exp(U(-3, 3));
        if (i % 50 == 0) { sa = U(1.5e-3, 3e-3); sb = U(1.5e-3, 3e-3); }  // float product < 1e-5: saturation
        if (i % 50 == 1) { sa = 1.2e-5; sb = 0.5; }          // float product just below 1e-5
        Eigen::Quaterniond rqa = qu.normalized(); rqa.coeffs() *= std::sqrt(sa);
        Eigen::Quaterniond rqb = randQuat(); rqb.coeffs() *= std::sqrt(sb);
        rxso3Ops<float>(rqa.cast<float>(), rqb.cast<float>(), p.cast<float>());
        double sad = sa, sbd = sb;
        if (i % 50 == 2) { sad = U(5e-6, 9e-6); sbd = U(5e-6, 9e-6); }  // double product < 1e-10: saturation
        Eigen::Quaterniond rqad = qu.normalized(); rqad.coeffs() *= std::sqrt(sad);
        Eigen::Quaterniond rqbd = rqb.normalized(); rqbd.coeffs() *= std::sqrt(sbd);
        rxso3Ops<double>(rqad, rqbd, p);
        rxso3Sr<float>((float)sa, quf.toRotationMatrix()); rxso3Sr<double>(sa, qu.normalized().toRotationMatrix());
        sim3fOps(rqa.cast<float>(), ta.cast<float>(), rqb.cast<float>(), tb.cast<float>(), p.cast<float>());
    }
    // Sophus, real: keyframe / frame poses (Twc and Tcw) and their relative poses; gyro increments
    for (auto& r : recs) {
        for (size_t k = 0; k < r.dtheta.size(); k++) {
            so3Exp<float>(r.dtheta[k].cast<float>()); so3Exp<double>(r.dtheta[k]);
        }
        auto addPose = [&](const Eigen::Quaterniond& q0, const Eigen::Vector3d& t0, const Eigen::Quaterniond& q1, const Eigen::Vector3d& t1) {
            Eigen::Vector3d p = t0 + randVec(2);
            so3Log<float>(q0.cast<float>()); so3Log<double>(q0);
            so3Ops<float>(q0.cast<float>(), q1.cast<float>(), p.cast<float>());
            se3Ops<float>(q0.cast<float>(), t0.cast<float>(), q1.cast<float>(), t1.cast<float>(), p.cast<float>());
            se3Ops<double>(q0, t0, q1, t1, p);
            Sophus::SE3f Twc(q0.cast<float>(), t0.cast<float>());
            Sophus::SE3f Tcw = Twc.inverse();
            se3Ops<float>(Tcw.unit_quaternion(), Eigen::Vector3f(Tcw.translation()), q1.cast<float>(), t1.cast<float>(), p.cast<float>());
        };
        for (size_t k = 0; k + 1 < r.q.size(); k++) addPose(r.q[k], r.t[k], r.q[k + 1], r.t[k + 1]);
        for (size_t k = 0; k + 1 < r.fq.size(); k += 3) addPose(r.fq[k], r.ft[k], r.fq[k + 1], r.ft[k + 1]);
    }

    // ---------------- g2o, synthetic ----------------
    for (int i = 0; i < n; i++) {
        Eigen::Quaterniond qa = rawQuat(), qb = rawQuat();
        Eigen::Vector3d ta = randVec(), tb = randVec(), v = randVec();
        gSe3qOps(qa, ta, qb, tb, v);
        gSe3qR(randQuat().normalized().toRotationMatrix(), ta);
        g2o::Vector6d u6; Eigen::Vector3d w = randOmega(); if (i % 3 == 0) w *= 1e-3;
        u6 << w, randVec(1);
        gSe3qExp(u6);
        // Sim3 update: sigma classes |sigma| < 1e-5 or not, theta classes < 1e-5 or not
        g2o::Vector7d u7; double sig = (i % 4 < 2) ? U(-0.9e-5, 0.9e-5) : U(-1.5, 1.5);
        if (i % 8 == 7) sig = 0;
        Eigen::Vector3d w7 = randOmega(); if (i % 2 == 0) w7 *= 1e-5 / std::max(1.0, w7.norm()) * U(0, 0.99);
        u7 << w7, randVec(1), sig;
        gSim3Upd(u7);
        // Sim3 ops on unit quaternions (as ORB-SLAM3 builds them), scale classes: 1, |log s| < 1e-5, generic
        double sa = (i % 3 == 0) ? 1.0 : (i % 3 == 1 ? std::exp(U(-0.9e-5, 0.9e-5)) : std::exp(U(-2, 2)));
        double sb = std::exp(U(-2, 2));
        Eigen::Quaterniond ua = randQuat().normalized(), ub = randQuat().normalized();
        gSim3Ops(ua, ta, sa, ub, tb, sb, v);
        gSim3R(randQuat().normalized().toRotationMatrix(), tb, sb);
    }
    // g2o, real: Tcw of keyframes as SE3Quat / Sim3 (LoopClosing / Optimizer build them from SE3d)
    for (auto& r : recs) {
        for (size_t k = 0; k + 1 < r.q.size(); k++) {
            Sophus::SE3d Twc0(r.q[k], r.t[k]), Twc1(r.q[k + 1], r.t[k + 1]);
            Sophus::SE3d T0 = Twc0.inverse(), T1 = Twc1.inverse();
            Eigen::Vector3d v = r.t[k] + randVec(2);
            gSe3qOps(T0.unit_quaternion(), T0.translation(), T1.unit_quaternion(), T1.translation(), v);
            Sophus::SE3d T01 = T0 * Twc1;
            g2o::Vector6d u6; u6 << T01.so3().log(), T01.translation();
            gSe3qExp(u6);
            gSim3Ops(T0.unit_quaternion(), T0.translation(), 1.0, T1.unit_quaternion(), T1.translation(), std::exp(U(-0.3, 0.3)), v);
            g2o::Vector7d u7; u7 << T01.so3().log(), T01.translation(), U(-0.2, 0.2);
            gSim3Upd(u7);
        }
    }

    // ---------------- Converter ----------------
    for (int i = 0; i < n; i++) {
        Eigen::Quaterniond q = rawQuat(); Eigen::Vector3d t = randVec();
        cToSE3Quat(q.cast<float>(), t.cast<float>());
        Eigen::Quaternionf qf = randQuat().cast<float>(); qf.normalize();
        Eigen::Matrix3f Rf = qf.toRotationMatrix();
        float T16[16] = {Rf(0, 0), Rf(0, 1), Rf(0, 2), (float)t(0), Rf(1, 0), Rf(1, 1), Rf(1, 2), (float)t(1),
                         Rf(2, 0), Rf(2, 1), Rf(2, 2), (float)t(2), 0, 0, 0, 1};
        cToSophusMat(T16);
        g2o::Sim3 S(randQuat().normalized(), randVec(), (i % 4 == 0) ? 1.0 : std::exp(U(-2, 2)));
        cToSophusSim3(S);
        Eigen::Matrix3d Rd = randQuat().normalized().toRotationMatrix();
        double R9[9]; for (int k = 0; k < 9; k++) R9[k] = Rd(k / 3, k % 3) + (i % 2 ? U(-1e-9, 1e-9) : 0);
        double t3[3] = {t(0), t(1), t(2)};
        cToMat3f(R9, t3);
    }
    for (auto& r : recs) {
        if (r.Tbc.size() == 16) cToSophusMat(r.Tbc.data());
        for (size_t k = 0; k < r.q.size(); k++) {
            cToSE3Quat(r.q[k].cast<float>(), r.t[k].cast<float>());
            Sophus::SE3d Tcw = Sophus::SE3d(r.q[k], r.t[k]).inverse();
            cToSophusSim3(g2o::Sim3(Tcw.unit_quaternion(), Tcw.translation(), std::exp(U(-0.5, 0.5))));
        }
    }

    // ---------------- GeometricTools ----------------
    // ComputeF12: real keyframe pose pairs with the recording's camera, plus random poses / cameras
    for (auto& r : recs) {
        float K[4] = {r.fx, r.fy, r.cx, r.cy};
        for (size_t k = 0; k < r.q.size(); k++) {
            for (size_t d : {1, 2, 5}) {
                if (k + d >= r.q.size()) continue;
                Sophus::SE3f T0 = Sophus::SE3f(r.q[k].cast<float>(), r.t[k].cast<float>()).inverse();
                Sophus::SE3f T1 = Sophus::SE3f(r.q[k + d].cast<float>(), r.t[k + d].cast<float>()).inverse();
                gtF12(T0.unit_quaternion(), Eigen::Vector3f(T0.translation()), K, T1.unit_quaternion(), Eigen::Vector3f(T1.translation()), K);
            }
        }
    }
    for (int i = 0; i < n; i++) {
        float K1[4] = {(float)U(300, 1600), (float)U(300, 1600), (float)U(200, 700), (float)U(150, 500)};
        float K2[4] = {K1[0], K1[1], K1[2], K1[3]};
        if (i % 2) { K2[0] = (float)U(300, 1600); K2[1] = K2[0]; }
        Eigen::Quaternionf q1 = randQuat().cast<float>(), q2 = randQuat().cast<float>();
        gtF12(q1, randVec().cast<float>(), K1, q2, randVec().cast<float>(), K2);
    }
    // Triangulate: real keyframe pose pairs; points in front of both cameras, projected with pixel
    // noise and unprojected through the Pinhole camera (as CreateNewMapPoints feeds it); plus
    // random poses and degenerate configurations (no parallax, identical rays)
    long nTriReal = 0;
    for (auto& r : recs) {
        for (size_t k = 0; k < r.q.size(); k++) {
            for (size_t d : {1, 3}) {
                if (k + d >= r.q.size()) continue;
                Sophus::SE3f T1w = Sophus::SE3f(r.q[k].cast<float>(), r.t[k].cast<float>()).inverse();
                Sophus::SE3f T2w = Sophus::SE3f(r.q[k + d].cast<float>(), r.t[k + d].cast<float>()).inverse();
                Eigen::Matrix<float, 3, 4> M1 = T1w.matrix3x4(), M2 = T2w.matrix3x4();
                for (int j = 0; j < 12; j++) {
                    // a point seen by camera 1 at a random pixel and depth
                    double u = U(0, r.w), v = U(0, r.h), z = std::exp(U(std::log(0.3), std::log(8.0)));
                    Eigen::Vector3d Xc1((u - r.cx) / r.fx * z, (v - r.cy) / r.fy * z, z);
                    Eigen::Vector3d Xw = T1w.inverse().cast<double>() * Xc1;
                    Eigen::Vector3d Xc2 = T2w.cast<double>() * Xw;
                    if (Xc2.z() <= 0.05) continue;
                    double u2 = r.fx * Xc2.x() / Xc2.z() + r.cx, v2 = r.fy * Xc2.y() / Xc2.z() + r.cy;
                    double nz = (j % 3 == 0) ? 0 : 0.7;
                    Eigen::Vector3f x1 = unprojectPx(r, u + nz * N01(), v + nz * N01());
                    Eigen::Vector3f x2 = unprojectPx(r, u2 + nz * N01(), v2 + nz * N01());
                    gtTri(x1, x2, M1, M2);
                    nTriReal++;
                }
            }
        }
    }
    for (int i = 0; i < n; i++) {
        Eigen::Quaternionf q1 = randQuat().cast<float>(), q2 = randQuat().cast<float>();
        q1.normalize(); q2.normalize();
        Sophus::SE3f T1(q1, randVec().cast<float>()), T2(q2, randVec().cast<float>());
        if (i % 20 == 0) T2 = T1;                                     // no parallax
        if (i % 20 == 1) T2 = Sophus::SE3f(q1, T1.translation() + Eigen::Vector3f(1e-4f, 0, 0));
        Eigen::Vector3f Xw = randVec(5).cast<float>();
        Eigen::Vector3f c1 = T1 * Xw, c2 = T2 * Xw;
        Eigen::Vector3f x1(c1.x() / c1.z(), c1.y() / c1.z(), 1), x2(c2.x() / c2.z(), c2.y() / c2.z(), 1);
        if (i % 2) { x1.x() += (float)U(-1e-3, 1e-3); x2.y() += (float)U(-1e-3, 1e-3); }
        if (i % 20 == 2) x2 = x1;
        if (i % 20 == 3) { x1 = Eigen::Vector3f(0, 0, 1); x2 = x1; T1 = Sophus::SE3f(); T2 = Sophus::SE3f(); }  // all-zero rows
        if (i % 20 == 4) {  // parallel rays from two centres: the null vector is the ray direction, x3Dh(3) == 0 -> false
            x1 = Eigen::Vector3f(0, 0, 1); x2 = x1; T1 = Sophus::SE3f(); T2 = Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f((float)U(0.1, 2), 0, 0));
        }
        gtTri(x1, x2, T1.matrix3x4(), T2.matrix3x4());
    }
    fprintf(stderr, "Triangulate returned false: %ld times\n", gTriFalse);
    fprintf(stderr, "triangulations from real poses: %ld; RxSO3 products saturated: %ld, skipped (Sophus would abort): %ld\n",
            nTriReal, gSaturated, gSkippedSaturation);

    wi(-1);  // end marker
    fclose(gOut);
    fprintf(stderr, "wrote %ld records (seed %llu, n %d)\n", gRecords, (unsigned long long)seed, n);
    return 0;
}
