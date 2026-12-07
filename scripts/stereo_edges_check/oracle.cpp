//
//  oracle.cpp (scripts/stereo_edges_check)
//  phonevio: verification of the stereo / two-camera optimiser error terms of the Swift port of
//  ORB-SLAM3 (OrbSlamSwift/G2oTypes.swift etc.).
//
//  The C++ side of the check. It uses the ORIGINAL ORB-SLAM3 and g2o classes of the C++ ORB-SLAM3 static
//  library (~/.orbslam3-upstream/build/macos/liborbslam3.a), feeds them seeded random but valid states and
//  measurements, and writes every input and every result to a text file; main.swift rebuilds the
//  same objects with OrbSlamSwift from the same bit patterns and compares.
//
//    oracle edges <out.txt> [n]    n random cases per edge type (default 3000):
//      CAM2   ImuCamPose(Frame*) of a frame with mpCamera2 (the num_cams > 1 block), then VertexPose
//             oplus over 0..2 random updates (both cameras updated); the pose of every V* record.
//      VST    EdgeStereo(cam_idx 0 or 1): computeError, chi2, Huber rho, both Jacobians.
//      VSTP   EdgeStereoOnlyPose: error, chi2, rho, Jacobian, GetHessian.
//      VMO    EdgeMono(cam_idx) on a two-camera pose: error, chi2, rho, isDepthPositive, Jacobians.
//      VMOP   EdgeMonoOnlyPose(Xw, cam_idx) on a two-camera pose: + GetHessian.
//      TB     EdgeSE3ProjectXYZToBody, TBP EdgeSE3ProjectXYZOnlyPoseToBody (mTrl as Optimizer.cc
//             builds it): error, chi2, rho, isDepthPositive, Jacobians.
//      SS     g2o::EdgeStereoSE3ProjectXYZ, SSP g2o::EdgeStereoSE3ProjectXYZOnlyPose (fx..bf from
//             float frame values as Optimizer.cc sets them): error, chi2, rho, isDepthPositive,
//             Jacobians.
//      Cameras: Pinhole and KannalaBrandt8 (random parameters around EuRoC / TUM-VI), any mix of
//      the two in a rig; 5 % of the points behind the camera; information Identity * invSigma2 or
//      (one case in five) a random SPD matrix.
//      Then border cases with the same records (borderCases(): camera centre, optical axis, z = 0,
//      -0, subnormal, 1/z outside the float range, overflow, bf = 0, chi2 exactly delta^2).
//    oracle ba <out.txt> [n]       n synthetic problems of each kind, optimised with g2o:
//      BA6  VertexSE3Expmap poses (first fixed) + marginalized points, EdgeStereoSE3ProjectXYZ,
//           EdgeSE3ProjectXYZ and EdgeSE3ProjectXYZToBody, Huber; BlockSolver_6_3 + LinearSolverEigen
//           + Levenberg, optimize(10) (GlobalBundleAdjustemnt / LocalBundleAdjustment).
//      PO   one VertexSE3Expmap, EdgeStereoSE3ProjectXYZOnlyPose, EdgeSE3ProjectXYZOnlyPose,
//           EdgeSE3ProjectXYZOnlyPoseToBody, Huber; BlockSolver_6_3 + LinearSolverDense + Levenberg,
//           optimize(10) (PoseOptimization).
//      BAI  VertexPose with two cameras (first fixed) + marginalized points, EdgeStereo(0),
//           EdgeMono(0), EdgeMono(1), Huber; BlockSolverX + LinearSolverEigen + Levenberg,
//           optimize(10) (LocalInertialBA without the IMU edges).
//      POI  one VertexPose with two cameras, EdgeStereoOnlyPose, EdgeMonoOnlyPose(0/1), Huber;
//           BlockSolverX + LinearSolverDense + GaussNewton, optimize(10)
//           (PoseInertialOptimizationLastFrame without the IMU edges).
//      Written: all inputs, the return of optimize, activeRobustChi2 before and after, every
//      edge's chi2 after, and every vertex's final estimate.
//
//  Output: one record per line, "<TAG> <values>", floats / doubles as bit patterns in hex
//  (%08x / %016llx), integers in decimal. Build: build.sh next to this file.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#include "Frame.h"
#include "G2oTypes.h"
#include "OptimizableTypes.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_sba.h"
#include "Thirdparty/g2o/g2o/core/jacobian_workspace.h"
#include "Thirdparty/g2o/g2o/core/sparse_optimizer.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_gauss_newton.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_eigen.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"

using namespace std;
using namespace ORB_SLAM3;

// Frame::mTrl is private: reach it with the explicit-instantiation access rule (legal C++).
template <typename Tag, typename Tag::type M> struct Rob { friend typename Tag::type get(Tag) { return M; } };
struct FrameTrl { typedef Sophus::SE3f Frame::*type; friend type get(FrameTrl); };
template struct Rob<FrameTrl, &Frame::mTrl>;

// MARK: - output

static FILE* gOut = nullptr;
static void putF(float v) { uint32_t u; memcpy(&u, &v, 4); fprintf(gOut, " %08x", u); }
static void putD(double v) { uint64_t u; memcpy(&u, &v, 8); fprintf(gOut, " %016llx", (unsigned long long)u); }
static void putI(long long v) { fprintf(gOut, " %lld", v); }
static void tag(const char* t) { fprintf(gOut, "%s", t); }
static void endl_() { fprintf(gOut, "\n"); }
static void putM3(const Eigen::Matrix3d& M) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putD(M(r, c)); }
static void putV3(const Eigen::Vector3d& v) { for (int i = 0; i < 3; i++) putD(v(i)); }
template <typename M> static void putMX(const M& m) {   // rows, cols, values row by row
    putI(m.rows()); putI(m.cols());
    for (int r = 0; r < m.rows(); r++) for (int c = 0; c < m.cols(); c++) putD(m(r, c));
}

// MARK: - seeded generator (inputs only; they are written to the file)

static uint64_t gRng = 0x9E3779B97F4A7C15ULL;
static double urand() {  // xorshift64*, [0, 1)
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double urange(double a, double b) { return a + (b - a) * urand(); }
static double gauss() { double u1 = urand() + 1e-300, u2 = urand(); return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2); }
static Eigen::Vector3d rv3(double s) { return Eigen::Vector3d(urange(-s, s), urange(-s, s), urange(-s, s)); }
static Eigen::Vector3d rdir() {
    Eigen::Vector3d v;
    do { v = rv3(1); } while (v.norm() < 0.1 || v.norm() > 1);
    return v / v.norm();
}
static Eigen::Matrix3d rrot(double maxAngle) { return Sophus::SO3d::exp(rdir() * urange(0, maxAngle)).matrix(); }
// a raw (not normalised) quaternion near the rotation of angle <= maxAngle; components (w, x, y, z)
static Eigen::Vector4d rquat(double maxAngle) {
    Eigen::Vector3d ax = rdir(); double a = urange(0, maxAngle);
    double s = urange(0.7, 1.4);   // not unit: the constructors normalise
    return Eigen::Vector4d(cos(a / 2) * s, ax(0) * sin(a / 2) * s, ax(1) * sin(a / 2) * s, ax(2) * sin(a / 2) * s);
}

// MARK: - cameras

struct Cam { int type; vector<float> p; GeometricCamera* c; };
static Cam makeCam(int type) {
    Cam k; k.type = type;
    if (type == 0) {
        float fx = (float)urange(250, 800);
        k.p = {fx, fx * (float)urange(0.98, 1.02), (float)urange(150, 400), (float)urange(120, 300)};
        k.c = new Pinhole(k.p);
    } else {
        float fx = (float)urange(150, 300);
        k.p = {fx, fx * (float)urange(0.98, 1.02), (float)urange(230, 280), (float)urange(230, 280),
               (float)(0.00348 * urange(0.5, 1.5)), (float)(0.00072 * urange(0.5, 1.5)),
               (float)(-0.00205 * urange(0.5, 1.5)), (float)(0.00020 * urange(0.5, 1.5))};
        k.c = new KannalaBrandt8(k.p);
    }
    return k;
}
static void putCam(const Cam& k) { putI(k.type); putI((long long)k.p.size()); for (float v : k.p) putF(v); }

// a point in front of the camera (5 % behind) within the field of view; KB8 allows wide angles
static Eigen::Vector3d randomXc(const Cam& k) {
    double z = urange(0.3, 15);
    Eigen::Vector3d Xc;
    if (k.type == 0) Xc = Eigen::Vector3d(urange(-0.7, 0.7) * z, urange(-0.5, 0.5) * z, z);
    else Xc = Eigen::Vector3d(urange(-2.5, 2.5) * z, urange(-2.5, 2.5) * z, z);
    if (urand() < 0.05) Xc(2) = -Xc(2);
    return Xc;
}
template <int D> static Eigen::Matrix<double, D, D> randomInfo() {
    double invSigma2 = 1.0 / pow(1.2, 2 * (int)(urand() * 8));
    Eigen::Matrix<double, D, D> I = Eigen::Matrix<double, D, D>::Identity() * invSigma2;
    if (urand() < 0.2) {
        Eigen::Matrix<double, D, D> A = Eigen::Matrix<double, D, D>::Random();
        I = A * A.transpose() + Eigen::Matrix<double, D, D>::Identity() * 0.1;
    }
    return I;
}
static double randomDelta() {
    double r = urand();
    if (r < 0.33) return sqrt(5.991);
    if (r < 0.66) return sqrt(7.815);
    return urange(0.3, 4);
}
template <typename E> static void putRho(E* e, double delta) {
    g2o::RobustKernelHuber rk; rk.setDelta(delta);
    Eigen::Vector3d rho; rk.robustify(e->chi2(), rho);
    putD(delta); putV3(rho);
}

static g2o::JacobianWorkspace gWS;
static void linearize(g2o::OptimizableGraph::Edge* e) { e->linearizeOplus(gWS); }

// MARK: - two-camera ImuCamPose from a Frame

struct RigFrame { Frame* F; Cam c0, c1; };
static void putQ4f(const Eigen::Vector4d& q) { for (int i = 0; i < 4; i++) putF((float)q(i)); }
static Eigen::Quaternionf q4f(const Eigen::Vector4d& q) { return Eigen::Quaternionf((float)q(0), (float)q(1), (float)q(2), (float)q(3)); }

static void putPoseAll(const ImuCamPose& p) {
    putM3(p.Rwb); putV3(p.twb);
    putI((long long)p.Rcw.size());
    for (size_t i = 0; i < p.Rcw.size(); i++) { putM3(p.Rcw[i]); putV3(p.tcw[i]); putM3(p.Rcb[i]); putV3(p.tcb[i]); putM3(p.Rbc[i]); putV3(p.tbc[i]); }
    putD(p.bf);
}

// Frame with mpCamera2: pose, IMU calibration, Trl, bf. Writes its inputs and the C++ ImuCamPose.
static VertexPose* makeRigPose(Cam& c0, Cam& c1) {
    Frame* F = new Frame();
    Eigen::Vector4d qcw = rquat(M_PI), qbc = rquat(M_PI), qrl = rquat(urand() < 0.7 ? 0.05 : 0.6);
    Eigen::Vector3f tcw = rv3(5).cast<float>(), tbc = rv3(0.2).cast<float>();
    Eigen::Vector3f trl((float)urange(-0.15, -0.05), (float)urange(-0.01, 0.01), (float)urange(-0.01, 0.01));
    if (urand() < 0.3) trl = rv3(0.3).cast<float>();
    float mbf = c0.p[0] * (float)urange(0.05, 0.15);
    F->SetPose(Sophus::SE3f(q4f(qcw), tcw));
    F->mImuCalib = IMU::Calib(Sophus::SE3f(q4f(qbc), tbc), 1e-3f, 1e-2f, 1e-5f, 1e-4f);
    (F->*get(FrameTrl())) = Sophus::SE3f(q4f(qrl), trl);
    F->mpCamera = c0.c; F->mpCamera2 = c1.c; F->mbf = mbf;
    VertexPose* VP = new VertexPose(F);
    tag("CAM2"); putCam(c0); putCam(c1);
    putQ4f(qrl); for (int i = 0; i < 3; i++) putF(trl(i));
    putPoseAll(VP->estimate());
    // oplus over 0..2 random updates (Update with both cameras)
    int nUpd = (int)(urand() * 3);
    putI(nUpd);
    for (int u = 0; u < nUpd; u++) {
        double upd[6]; for (int j = 0; j < 6; j++) { upd[j] = urange(-0.1, 0.1); putD(upd[j]); }
        VP->oplus(upd);
    }
    putPoseAll(VP->estimate());
    endl_();
    delete F;
    return VP;
}

// MARK: - border cases (written after the random cases, same record formats)
//
// Inputs the random cases never reach: the camera centre, points on the optical axis (KB8 r = 0),
// z = +0 / -0 / negative subnormal, 1/z beyond FLT_MAX or below FLT_MIN (the float invz of g2o's
// cam_project), squares that overflow, bf = 0, and chi2 exactly at the Huber threshold delta^2
// (and one ulp either side). Poses and rigs are the identity, so the camera-frame point is the
// world point bit for bit and these values reach the projection unchanged.

static const double kBorderX[][3] = {
    {0.4, -0.3, 2.0},          // ordinary point
    {0.0, 0.0, 3.0},           // on the optical axis
    {0.0, 0.0, -3.0},          // on the axis, behind
    {1.0, -2.0, 0.0},          // z = 0
    {0.0, 0.0, 0.0},           // the camera centre
    {0.0, 1.0, 0.0},           // z = 0, x = 0
    {1.0, 2.0, -0.0},          // z = -0
    {1e-3, 2e-3, 1e-40},       // 1/z beyond FLT_MAX
    {1.0, 1.0, 1e-300},        // 1/z^2 overflows
    {3.0, 4.0, 1e40},          // 1/z below FLT_MIN (float subnormal)
    {3.0, 4.0, 1e300},         // 1/z rounds to float 0
    {2.0, 1.0, -5e-324},       // negative subnormal z
    {1e200, -1e200, 1e200},    // squares overflow
    {-0.7, 0.5, 1.0},          // wide angle (Pinhole corner)
    {5.0, -4.0, 0.1},          // very wide angle (KB8 theta near pi/2)
};
static const int kNBorder = sizeof(kBorderX) / sizeof(kBorderX[0]);

// CAM2 record of an identity rig: Tcw = Identity, Trl = Identity, random Tbc, no oplus.
static VertexPose* makeIdentityRig(Cam& c0, Cam& c1, float mbf) {
    Frame* F = new Frame();
    Eigen::Vector4d qid(1, 0, 0, 0), qbc = rquat(M_PI);
    Eigen::Vector3f z3(0, 0, 0), tbc = rv3(0.2).cast<float>();
    F->SetPose(Sophus::SE3f(q4f(qid), z3));
    F->mImuCalib = IMU::Calib(Sophus::SE3f(q4f(qbc), tbc), 1e-3f, 1e-2f, 1e-5f, 1e-4f);
    (F->*get(FrameTrl())) = Sophus::SE3f(q4f(qid), z3);
    F->mpCamera = c0.c; F->mpCamera2 = c1.c; F->mbf = mbf;
    VertexPose* VP = new VertexPose(F);
    tag("CAM2"); putCam(c0); putCam(c1);
    putQ4f(qid); for (int i = 0; i < 3; i++) putF(z3(i));
    putPoseAll(VP->estimate());
    putI(0);
    putPoseAll(VP->estimate());
    endl_();
    delete F;
    return VP;
}

static void emitVST(VertexPose* VP, int cam_idx, const Eigen::Vector3d& Xw, const Eigen::Vector3d& obs, const Eigen::Matrix3d& info, double delta) {
    g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
    EdgeStereo* e = new EdgeStereo(cam_idx);
    e->setVertex(0, VPt); e->setVertex(1, VP); e->setMeasurement(obs); e->setInformation(info);
    tag("VST"); putI(cam_idx); putV3(Xw); putV3(obs); putMX(info);
    e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
    endl_();
    delete e; delete VPt;
}
static void emitVSTP(VertexPose* VP, int cam_idx, const Eigen::Vector3f& Xwf, const Eigen::Vector3d& obs, const Eigen::Matrix3d& info, double delta) {
    EdgeStereoOnlyPose* e = new EdgeStereoOnlyPose(Xwf, cam_idx);
    e->setVertex(0, VP); e->setMeasurement(obs); e->setInformation(info);
    tag("VSTP"); putI(cam_idx); for (int i = 0; i < 3; i++) putF(Xwf(i)); putV3(obs); putMX(info);
    e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
    putMX(Eigen::MatrixXd(e->GetHessian()));
    endl_();
    delete e;
}
static void emitVMO(VertexPose* VP, int cam_idx, const Eigen::Vector3d& Xw, const Eigen::Vector2d& obs, const Eigen::Matrix2d& info, double delta) {
    g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
    EdgeMono* e = new EdgeMono(cam_idx);
    e->setVertex(0, VPt); e->setVertex(1, VP); e->setMeasurement(obs); e->setInformation(info);
    tag("VMO"); putI(cam_idx); putV3(Xw); putD(obs(0)); putD(obs(1)); putMX(info);
    e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
    putI(e->isDepthPositive() ? 1 : 0);
    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
    endl_();
    delete e; delete VPt;
}
static void emitVMOP(VertexPose* VP, int cam_idx, const Eigen::Vector3f& Xwf, const Eigen::Vector2d& obs, const Eigen::Matrix2d& info, double delta) {
    EdgeMonoOnlyPose* e = new EdgeMonoOnlyPose(Xwf, cam_idx);
    e->setVertex(0, VP); e->setMeasurement(obs); e->setInformation(info);
    tag("VMOP"); putI(cam_idx); for (int i = 0; i < 3; i++) putF(Xwf(i)); putD(obs(0)); putD(obs(1)); putMX(info);
    e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
    putI(e->isDepthPositive() ? 1 : 0);
    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
    putMX(Eigen::MatrixXd(e->GetHessian()));
    endl_();
    delete e;
}
// TB (onlyPose false) / TBP (true) with identity Tlw and Trl
static void emitTB(bool onlyPose, Cam& ck, const Eigen::Vector3d& Xw, const Eigen::Vector2d& obs, const Eigen::Matrix2d& info, double delta) {
    Eigen::Vector4d q(1, 0, 0, 0); Eigen::Vector3d t(0, 0, 0);
    g2o::VertexSE3Expmap* VS = new g2o::VertexSE3Expmap();
    VS->setEstimate(g2o::SE3Quat(Eigen::Quaterniond(q(0), q(1), q(2), q(3)), t));
    Eigen::Vector3f trl(0, 0, 0);
    Sophus::SE3f Trl(q4f(q), trl);
    g2o::SE3Quat mTrl(Trl.unit_quaternion().cast<double>(), Trl.translation().cast<double>());
    tag(onlyPose ? "TBP" : "TB"); putCam(ck); for (int i = 0; i < 4; i++) putD(q(i)); putV3(t);
    putQ4f(q); for (int i = 0; i < 3; i++) putF(trl(i));
    putV3(Xw); putD(obs(0)); putD(obs(1)); putMX(info);
    if (!onlyPose) {
        g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
        EdgeSE3ProjectXYZToBody* e = new EdgeSE3ProjectXYZToBody();
        e->setVertex(0, VPt); e->setVertex(1, VS); e->setMeasurement(obs); e->setInformation(info);
        e->mTrl = mTrl; e->pCamera = ck.c;
        e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
        delete e; delete VPt;
    } else {
        EdgeSE3ProjectXYZOnlyPoseToBody* e = new EdgeSE3ProjectXYZOnlyPoseToBody();
        e->setVertex(0, VS); e->setMeasurement(obs); e->setInformation(info);
        e->mTrl = mTrl; e->pCamera = ck.c; e->Xw = Xw;
        e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
        delete e;
    }
    endl_();
    delete VS;
}
// SS (onlyPose false) / SSP (true) with identity pose
static void emitSS(bool onlyPose, float fx, float fy, float cx, float cy, float mbf, const Eigen::Vector3d& Xw, const Eigen::Vector3d& obs, const Eigen::Matrix3d& info, double delta) {
    Eigen::Vector4d q(1, 0, 0, 0); Eigen::Vector3d t(0, 0, 0);
    g2o::VertexSE3Expmap* VS = new g2o::VertexSE3Expmap();
    VS->setEstimate(g2o::SE3Quat(Eigen::Quaterniond(q(0), q(1), q(2), q(3)), t));
    tag(onlyPose ? "SSP" : "SS"); putF(fx); putF(fy); putF(cx); putF(cy); putF(mbf);
    for (int i = 0; i < 4; i++) putD(q(i)); putV3(t); putV3(Xw); putV3(obs); putMX(info);
    if (!onlyPose) {
        g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
        g2o::EdgeStereoSE3ProjectXYZ* e = new g2o::EdgeStereoSE3ProjectXYZ();
        e->setVertex(0, VPt); e->setVertex(1, VS); e->setMeasurement(obs); e->setInformation(info);
        e->fx = fx; e->fy = fy; e->cx = cx; e->cy = cy; e->bf = mbf;
        e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
        delete e; delete VPt;
    } else {
        g2o::EdgeStereoSE3ProjectXYZOnlyPose* e = new g2o::EdgeStereoSE3ProjectXYZOnlyPose();
        e->setVertex(0, VS); e->setMeasurement(obs); e->setInformation(info);
        e->fx = fx; e->fy = fy; e->cx = cx; e->cy = cy; e->bf = mbf; e->Xw = Xw;
        e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
        delete e;
    }
    endl_();
    delete VS;
}

static void borderCases() {
    const double huberDeltas[3] = {1.0, nextafter(1.0, 0.0), nextafter(1.0, 2.0)};
    for (int pair = 0; pair < 4; pair++) {
        // rigs: Pinhole + Pinhole, Pinhole + KB8, KB8 + Pinhole, KB8 + KB8; pair 3 has bf = 0
        Cam c0 = makeCam(pair >= 2 ? 1 : 0), c1 = makeCam(pair == 1 || pair == 3 ? 1 : 0);
        float mbf = pair == 3 ? 0.0f : c0.p[0] * 0.11f;
        VertexPose* VP = makeIdentityRig(c0, c1, mbf);
        for (int cam_idx = 0; cam_idx < 2; cam_idx++) {
            for (int s = 0; s < kNBorder; s++) {
                Eigen::Vector3d Xw(kBorderX[s][0], kBorderX[s][1], kBorderX[s][2]);
                Eigen::Vector3f Xwf = Xw.cast<float>();
                Eigen::Vector3d obs(300.5, 200.25, 280.125);
                Eigen::Matrix3d info3 = (s % 3 == 2) ? randomInfo<3>() : Eigen::Matrix3d::Identity();
                Eigen::Matrix2d info2 = (s % 3 == 2) ? randomInfo<2>() : Eigen::Matrix2d::Identity();
                emitVST(VP, cam_idx, Xw, obs, info3, sqrt(7.815));
                emitVSTP(VP, cam_idx, Xwf, obs, info3, sqrt(7.815));
                emitVMO(VP, cam_idx, Xw, obs.head<2>(), info2, sqrt(5.991));
                emitVMOP(VP, cam_idx, Xwf, obs.head<2>(), info2, sqrt(5.991));
            }
            // chi2 exactly 1 (error (1, 0, 0) at the principal point): Huber delta 1 and 1 -/+ 1 ulp
            const Cam& ck = cam_idx == 0 ? c0 : c1;
            Eigen::Vector3d X1(0, 0, 1);
            Eigen::Vector3d obs3((double)ck.p[2] + 1.0, (double)ck.p[3], (double)ck.p[2] - (double)mbf);
            for (double d : huberDeltas) {
                emitVST(VP, cam_idx, X1, obs3, Eigen::Matrix3d::Identity(), d);
                emitVSTP(VP, cam_idx, X1.cast<float>(), obs3, Eigen::Matrix3d::Identity(), d);
                emitVMO(VP, cam_idx, X1, obs3.head<2>(), Eigen::Matrix2d::Identity(), d);
                emitVMOP(VP, cam_idx, X1.cast<float>(), obs3.head<2>(), Eigen::Matrix2d::Identity(), d);
            }
        }
        delete VP;
    }
    for (int type = 0; type < 2; type++) {
        Cam ck = makeCam(type);
        for (int s = 0; s < kNBorder; s++) {
            Eigen::Vector3d Xw(kBorderX[s][0], kBorderX[s][1], kBorderX[s][2]);
            Eigen::Matrix2d info2 = (s % 3 == 2) ? randomInfo<2>() : Eigen::Matrix2d::Identity();
            emitTB(false, ck, Xw, Eigen::Vector2d(300.5, 200.25), info2, sqrt(5.991));
            emitTB(true, ck, Xw, Eigen::Vector2d(300.5, 200.25), info2, sqrt(5.991));
        }
        Eigen::Vector2d obs2((double)ck.p[2] + 1.0, (double)ck.p[3]);
        for (double d : huberDeltas) {
            emitTB(false, ck, Eigen::Vector3d(0, 0, 1), obs2, Eigen::Matrix2d::Identity(), d);
            emitTB(true, ck, Eigen::Vector3d(0, 0, 1), obs2, Eigen::Matrix2d::Identity(), d);
        }
    }
    for (int b = 0; b < 2; b++) {   // b = 1: bf = 0
        Cam ck = makeCam(0);
        float fx = ck.p[0], fy = ck.p[1], cx = ck.p[2], cy = ck.p[3], mbf = b ? 0.0f : fx * 0.11f;
        for (int s = 0; s < kNBorder; s++) {
            Eigen::Vector3d Xw(kBorderX[s][0], kBorderX[s][1], kBorderX[s][2]);
            Eigen::Matrix3d info3 = (s % 3 == 2) ? randomInfo<3>() : Eigen::Matrix3d::Identity();
            emitSS(false, fx, fy, cx, cy, mbf, Xw, Eigen::Vector3d(300.5, 200.25, 280.125), info3, sqrt(7.815));
            emitSS(true, fx, fy, cx, cy, mbf, Xw, Eigen::Vector3d(300.5, 200.25, 280.125), info3, sqrt(7.815));
        }
        Eigen::Vector3d obs3((double)cx + 1.0, (double)cy, (double)cx - (double)mbf);
        for (double d : huberDeltas) {
            emitSS(false, fx, fy, cx, cy, mbf, Eigen::Vector3d(0, 0, 1), obs3, Eigen::Matrix3d::Identity(), d);
            emitSS(true, fx, fy, cx, cy, mbf, Eigen::Vector3d(0, 0, 1), obs3, Eigen::Matrix3d::Identity(), d);
        }
    }
}

// MARK: - edges mode

static int modeEdges(const char* path, int n) {
    gOut = fopen(path, "w");
    if (!gOut) { perror(path); return 2; }
    gWS.updateSize(4, 6 * 6);
    gWS.allocate();

    for (int k = 0; k < n; k++) {
        // VertexPose based: EdgeStereo, EdgeStereoOnlyPose, EdgeMono, EdgeMonoOnlyPose
        for (int kind = 0; kind < 4; kind++) {
            Cam c0 = makeCam(urand() < 0.6 ? 0 : 1), c1 = makeCam(urand() < 0.6 ? c0.type : 1 - c0.type);
            VertexPose* VP = makeRigPose(c0, c1);
            int cam_idx = urand() < 0.5 ? 0 : 1;
            const ImuCamPose& p = VP->estimate();
            const Cam& ck = cam_idx == 0 ? c0 : c1;
            Eigen::Vector3d Xc = randomXc(ck);
            Eigen::Vector3d Xw = p.Rcw[cam_idx].transpose() * (Xc - p.tcw[cam_idx]);
            double delta = randomDelta();
            if (kind == 0 || kind == 1) {
                Eigen::Vector2d uv = ck.c->project(Xc);
                Eigen::Vector3d obs(uv(0) + urange(-3, 3), uv(1) + urange(-3, 3), uv(0) - p.bf / Xc(2) + urange(-3, 3));
                Eigen::Matrix3d info = randomInfo<3>();
                if (kind == 0) {
                    g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
                    EdgeStereo* e = new EdgeStereo(cam_idx);
                    e->setVertex(0, VPt); e->setVertex(1, VP); e->setMeasurement(obs); e->setInformation(info);
                    tag("VST"); putI(cam_idx); putV3(Xw); putV3(obs); putMX(info);
                    e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
                    endl_();
                    delete e; delete VPt;
                } else {
                    Eigen::Vector3f Xwf = Xw.cast<float>();
                    EdgeStereoOnlyPose* e = new EdgeStereoOnlyPose(Xwf, cam_idx);
                    e->setVertex(0, VP); e->setMeasurement(obs); e->setInformation(info);
                    tag("VSTP"); putI(cam_idx); for (int i = 0; i < 3; i++) putF(Xwf(i)); putV3(obs); putMX(info);
                    e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
                    putMX(Eigen::MatrixXd(e->GetHessian()));
                    endl_();
                    delete e;
                }
            } else {
                Eigen::Vector2d uv = ck.c->project(Xc);
                Eigen::Vector2d obs(uv(0) + urange(-3, 3), uv(1) + urange(-3, 3));
                Eigen::Matrix2d info = randomInfo<2>();
                if (kind == 2) {
                    g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
                    EdgeMono* e = new EdgeMono(cam_idx);
                    e->setVertex(0, VPt); e->setVertex(1, VP); e->setMeasurement(obs); e->setInformation(info);
                    tag("VMO"); putI(cam_idx); putV3(Xw); putD(obs(0)); putD(obs(1)); putMX(info);
                    e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
                    putI(e->isDepthPositive() ? 1 : 0);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
                    endl_();
                    delete e; delete VPt;
                } else {
                    Eigen::Vector3f Xwf = Xw.cast<float>();
                    EdgeMonoOnlyPose* e = new EdgeMonoOnlyPose(Xwf, cam_idx);
                    e->setVertex(0, VP); e->setMeasurement(obs); e->setInformation(info);
                    tag("VMOP"); putI(cam_idx); for (int i = 0; i < 3; i++) putF(Xwf(i)); putD(obs(0)); putD(obs(1)); putMX(info);
                    e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
                    putI(e->isDepthPositive() ? 1 : 0);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
                    putMX(Eigen::MatrixXd(e->GetHessian()));
                    endl_();
                    delete e;
                }
            }
            delete VP;   // cameras are not deleted: ~GeometricCamera is not virtual
        }

        // SE3Quat based: the ...ToBody edges and g2o's stereo edges
        for (int kind = 0; kind < 4; kind++) {
            Cam ck = makeCam(kind < 2 && urand() < 0.5 ? 1 : 0);
            Eigen::Vector4d q = rquat(M_PI);
            Eigen::Vector3d t = rv3(5);
            g2o::VertexSE3Expmap* VS = new g2o::VertexSE3Expmap();
            VS->setEstimate(g2o::SE3Quat(Eigen::Quaterniond(q(0), q(1), q(2), q(3)), t));
            const g2o::SE3Quat Tlw = VS->estimate();
            double delta = randomDelta();
            if (kind < 2) {
                Eigen::Vector4d qrl = rquat(urand() < 0.7 ? 0.05 : 0.6);
                Eigen::Vector3f trl((float)urange(-0.15, -0.05), (float)urange(-0.01, 0.01), (float)urange(-0.01, 0.01));
                if (urand() < 0.3) trl = rv3(0.3).cast<float>();
                Sophus::SE3f Trl(q4f(qrl), trl);
                g2o::SE3Quat mTrl(Trl.unit_quaternion().cast<double>(), Trl.translation().cast<double>());
                // the point in the right camera
                Eigen::Vector3d Xr = randomXc(ck);
                Eigen::Vector3d Xw = Tlw.inverse().map(mTrl.inverse().map(Xr));
                Eigen::Vector2d uv = ck.c->project(Xr);
                Eigen::Vector2d obs(uv(0) + urange(-3, 3), uv(1) + urange(-3, 3));
                Eigen::Matrix2d info = randomInfo<2>();
                if (kind == 0) {
                    g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
                    EdgeSE3ProjectXYZToBody* e = new EdgeSE3ProjectXYZToBody();
                    e->setVertex(0, VPt); e->setVertex(1, VS); e->setMeasurement(obs); e->setInformation(info);
                    e->mTrl = mTrl; e->pCamera = ck.c;
                    tag("TB"); putCam(ck); for (int i = 0; i < 4; i++) putD(q(i)); putV3(t);
                    putQ4f(qrl); for (int i = 0; i < 3; i++) putF(trl(i));
                    putV3(Xw); putD(obs(0)); putD(obs(1)); putMX(info);
                    e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
                    putI(e->isDepthPositive() ? 1 : 0);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
                    endl_();
                    delete e; delete VPt;
                } else {
                    EdgeSE3ProjectXYZOnlyPoseToBody* e = new EdgeSE3ProjectXYZOnlyPoseToBody();
                    e->setVertex(0, VS); e->setMeasurement(obs); e->setInformation(info);
                    e->mTrl = mTrl; e->pCamera = ck.c; e->Xw = Xw;
                    tag("TBP"); putCam(ck); for (int i = 0; i < 4; i++) putD(q(i)); putV3(t);
                    putQ4f(qrl); for (int i = 0; i < 3; i++) putF(trl(i));
                    putV3(Xw); putD(obs(0)); putD(obs(1)); putMX(info);
                    e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
                    putI(e->isDepthPositive() ? 1 : 0);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
                    endl_();
                    delete e;
                }
            } else {
                float fx = ck.p[0], fy = ck.p[1], cx = ck.p[2], cy = ck.p[3], mbf = fx * (float)urange(0.05, 0.15);
                Eigen::Vector3d Xc = randomXc(ck);
                Eigen::Vector3d Xw = Tlw.inverse().map(Xc);
                double u = fx * Xc(0) / Xc(2) + cx, v = fy * Xc(1) / Xc(2) + cy;
                Eigen::Vector3d obs(u + urange(-3, 3), v + urange(-3, 3), u - mbf / Xc(2) + urange(-3, 3));
                Eigen::Matrix3d info = randomInfo<3>();
                if (kind == 2) {
                    g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
                    g2o::EdgeStereoSE3ProjectXYZ* e = new g2o::EdgeStereoSE3ProjectXYZ();
                    e->setVertex(0, VPt); e->setVertex(1, VS); e->setMeasurement(obs); e->setInformation(info);
                    e->fx = fx; e->fy = fy; e->cx = cx; e->cy = cy; e->bf = mbf;
                    tag("SS"); putF(fx); putF(fy); putF(cx); putF(cy); putF(mbf);
                    for (int i = 0; i < 4; i++) putD(q(i)); putV3(t); putV3(Xw); putV3(obs); putMX(info);
                    e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
                    putI(e->isDepthPositive() ? 1 : 0);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
                    endl_();
                    delete e; delete VPt;
                } else {
                    g2o::EdgeStereoSE3ProjectXYZOnlyPose* e = new g2o::EdgeStereoSE3ProjectXYZOnlyPose();
                    e->setVertex(0, VS); e->setMeasurement(obs); e->setInformation(info);
                    e->fx = fx; e->fy = fy; e->cx = cx; e->cy = cy; e->bf = mbf; e->Xw = Xw;
                    tag("SSP"); putF(fx); putF(fy); putF(cx); putF(cy); putF(mbf);
                    for (int i = 0; i < 4; i++) putD(q(i)); putV3(t); putV3(Xw); putV3(obs); putMX(info);
                    e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
                    putI(e->isDepthPositive() ? 1 : 0);
                    linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
                    endl_();
                    delete e;
                }
            }
            delete VS;
        }
    }
    borderCases();
    fclose(gOut);
    return 0;
}

// MARK: - ba mode

// A rig moving along a smooth path; first camera looks along +z.
struct RigTruth { vector<Eigen::Matrix3d> Rwb; vector<Eigen::Vector3d> twb; };
static RigTruth makePath(int nP) {
    RigTruth T;
    for (int i = 0; i < nP; i++) {
        T.Rwb.push_back(Sophus::SO3d::exp(Eigen::Vector3d(0.02 * i, 0.05 * i, 0.01 * i) + rv3(0.02)).matrix());
        T.twb.push_back(Eigen::Vector3d(0.3 * i, 0.05 * i, 0.02 * i) + rv3(0.05));
    }
    return T;
}

static g2o::SE3Quat perturb(const g2o::SE3Quat& T, double rs, double ts, Eigen::Vector4d& qraw, Eigen::Vector3d& traw) {
    Eigen::Matrix3d R = rrot(rs) * T.rotation().toRotationMatrix();
    Eigen::Quaterniond q(R);
    double s = urange(0.9, 1.1);
    qraw = Eigen::Vector4d(q.w() * s, q.x() * s, q.y() * s, q.z() * s);
    traw = T.translation() + rv3(ts);
    return g2o::SE3Quat(Eigen::Quaterniond(qraw(0), qraw(1), qraw(2), qraw(3)), traw);
}

static void putResults(g2o::SparseOptimizer& opt, double chiBefore, int its, const vector<g2o::OptimizableGraph::Edge*>& edges) {
    opt.computeActiveErrors();
    putD(chiBefore); putI(its); putD(opt.activeRobustChi2());
    putI((long long)edges.size());
    for (auto* e : edges) putD(e->chi2());
}

// BA6 / PO: SE3Quat poses. stereoKind: 0 = BA6, 1 = PO
static void problemSE3(int kind) {
    const bool onlyPose = (kind == 1);
    int nP = onlyPose ? 1 : 3 + (int)(urand() * 5);
    int nX = onlyPose ? 40 + (int)(urand() * 80) : 30 + (int)(urand() * 80);
    Cam cl = makeCam(0), cr = makeCam(urand() < 0.5 ? 0 : 1);
    float fx = cl.p[0], fy = cl.p[1], cx = cl.p[2], cy = cl.p[3];
    float mbf = fx * 0.11f;
    Eigen::Vector4d qrl = rquat(0.03);
    Eigen::Vector3f trl(-0.11f, (float)urange(-0.005, 0.005), (float)urange(-0.005, 0.005));
    Sophus::SE3f Trl(q4f(qrl), trl);
    g2o::SE3Quat mTrl(Trl.unit_quaternion().cast<double>(), Trl.translation().cast<double>());

    g2o::SparseOptimizer opt;
    g2o::OptimizationAlgorithmLevenberg* solver;
    if (onlyPose) {
        auto* ls = new g2o::LinearSolverDense<g2o::BlockSolver_6_3::PoseMatrixType>();
        solver = new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolver_6_3(ls));
    } else {
        auto* ls = new g2o::LinearSolverEigen<g2o::BlockSolver_6_3::PoseMatrixType>();
        solver = new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolver_6_3(ls));
    }
    opt.setAlgorithm(solver);

    tag(onlyPose ? "PO" : "BA6"); putCam(cl); putCam(cr); putF(mbf); putQ4f(qrl); for (int i = 0; i < 3; i++) putF(trl(i));
    RigTruth P = makePath(nP);
    vector<g2o::SE3Quat> Ttrue(nP);
    putI(nP);
    for (int i = 0; i < nP; i++) {
        Ttrue[i] = g2o::SE3Quat(P.Rwb[i].transpose(), -P.Rwb[i].transpose() * P.twb[i]);
        Eigen::Vector4d qraw; Eigen::Vector3d traw;
        g2o::SE3Quat Tinit = perturb(Ttrue[i], 0.03, 0.08, qraw, traw);
        auto* v = new g2o::VertexSE3Expmap(); v->setEstimate(Tinit); v->setId(i); v->setFixed(!onlyPose && i == 0);
        opt.addVertex(v);
        putI(i); putI(v->fixed() ? 1 : 0); for (int j = 0; j < 4; j++) putD(qraw(j)); putV3(traw);
    }
    // points in front of the cameras
    vector<Eigen::Vector3d> Xtrue(nX);
    for (int j = 0; j < nX; j++) {
        Eigen::Vector3d Xc(urange(-0.6, 0.6), urange(-0.4, 0.4), 1); Xc *= urange(1, 12);
        Xtrue[j] = Ttrue[(int)(urand() * nP)].inverse().map(Xc);
    }
    vector<g2o::OptimizableGraph::Edge*> edges;
    const int base = nP;
    if (!onlyPose) {
        putI(nX);
        for (int j = 0; j < nX; j++) {
            Eigen::Vector3d X0 = Xtrue[j] + rv3(0.1);
            auto* v = new g2o::VertexSBAPointXYZ(); v->setEstimate(X0); v->setId(base + j); v->setMarginalized(true);
            opt.addVertex(v);
            putV3(X0);
        }
    }
    // edges: type 0 stereo, 1 mono, 2 right (ToBody)
    vector<int> et, ev0, ev1; vector<Eigen::Vector3d> eobs; vector<double> einf, edel; vector<Eigen::Vector3d> exw;
    for (int i = 0; i < nP; i++) for (int j = 0; j < nX; j++) {
        Eigen::Vector3d Xc = Ttrue[i].map(Xtrue[j]);
        if (Xc(2) < 0.2) continue;
        double u = fx * Xc(0) / Xc(2) + cx, v = fy * Xc(1) / Xc(2) + cy;
        double r = urand();
        int type = r < 0.45 ? 0 : (r < 0.75 ? 1 : 2);
        bool outlier = urand() < 0.05;
        double sigma = 1.2 * (int)(urand() * 3);
        double noise = outlier ? 20 : 1;
        Eigen::Vector3d obs;
        if (type == 0) obs = Eigen::Vector3d(u + gauss() * noise, v + gauss() * noise, u - mbf / Xc(2) + gauss() * noise);
        else if (type == 1) obs = Eigen::Vector3d(u + gauss() * noise, v + gauss() * noise, 0);
        else {
            Eigen::Vector3d Xr = mTrl.map(Xc);
            if (Xr(2) < 0.2) continue;
            Eigen::Vector2d uv = cr.c->project(Xr);
            obs = Eigen::Vector3d(uv(0) + gauss() * noise, uv(1) + gauss() * noise, 0);
        }
        double invSigma2 = 1.0 / pow(1.2, sigma);
        double delta = type == 0 ? sqrt(7.815) : sqrt(5.991);
        if (urand() < 0.1) delta = 0;   // no robust kernel
        et.push_back(type); ev0.push_back(base + j); ev1.push_back(i); eobs.push_back(obs); einf.push_back(invSigma2); edel.push_back(delta);
        exw.push_back(Xtrue[j] + rv3(0.02));
    }
    putI((long long)et.size());
    for (size_t k = 0; k < et.size(); k++) {
        g2o::OptimizableGraph::Edge* e = nullptr;
        int type = et[k];
        if (!onlyPose) {
            if (type == 0) {
                auto* s = new g2o::EdgeStereoSE3ProjectXYZ();
                s->setVertex(0, opt.vertex(ev0[k])); s->setVertex(1, opt.vertex(ev1[k])); s->setMeasurement(eobs[k]);
                s->setInformation(Eigen::Matrix3d::Identity() * einf[k]);
                s->fx = fx; s->fy = fy; s->cx = cx; s->cy = cy; s->bf = mbf; e = s;
            } else if (type == 1) {
                auto* s = new ORB_SLAM3::EdgeSE3ProjectXYZ();
                s->setVertex(0, opt.vertex(ev0[k])); s->setVertex(1, opt.vertex(ev1[k])); s->setMeasurement(eobs[k].head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * einf[k]); s->pCamera = cl.c; e = s;
            } else {
                auto* s = new EdgeSE3ProjectXYZToBody();
                s->setVertex(0, opt.vertex(ev0[k])); s->setVertex(1, opt.vertex(ev1[k])); s->setMeasurement(eobs[k].head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * einf[k]); s->mTrl = mTrl; s->pCamera = cr.c; e = s;
            }
        } else {
            if (type == 0) {
                auto* s = new g2o::EdgeStereoSE3ProjectXYZOnlyPose();
                s->setVertex(0, opt.vertex(0)); s->setMeasurement(eobs[k]);
                s->setInformation(Eigen::Matrix3d::Identity() * einf[k]);
                s->fx = fx; s->fy = fy; s->cx = cx; s->cy = cy; s->bf = mbf; s->Xw = exw[k]; e = s;
            } else if (type == 1) {
                auto* s = new ORB_SLAM3::EdgeSE3ProjectXYZOnlyPose();
                s->setVertex(0, opt.vertex(0)); s->setMeasurement(eobs[k].head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * einf[k]); s->pCamera = cl.c; s->Xw = exw[k]; e = s;
            } else {
                auto* s = new EdgeSE3ProjectXYZOnlyPoseToBody();
                s->setVertex(0, opt.vertex(0)); s->setMeasurement(eobs[k].head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * einf[k]); s->mTrl = mTrl; s->pCamera = cr.c; s->Xw = exw[k]; e = s;
            }
        }
        if (edel[k] > 0) { auto* rk = new g2o::RobustKernelHuber; e->setRobustKernel(rk); rk->setDelta(edel[k]); }
        opt.addEdge(e);
        edges.push_back(e);
        putI(type); putI(ev0[k]); putI(ev1[k]); putV3(eobs[k]); putD(einf[k]); putD(edel[k]);
        if (onlyPose) putV3(exw[k]);
    }
    opt.initializeOptimization();
    opt.computeActiveErrors();
    double chiBefore = opt.activeRobustChi2();
    int its = opt.optimize(10);
    putResults(opt, chiBefore, its, edges);
    for (int i = 0; i < nP; i++) {
        g2o::SE3Quat T = static_cast<g2o::VertexSE3Expmap*>(opt.vertex(i))->estimate();
        Eigen::Quaterniond q = T.rotation(); putD(q.w()); putD(q.x()); putD(q.y()); putD(q.z()); putV3(T.translation());
    }
    if (!onlyPose) for (int j = 0; j < nX; j++) putV3(static_cast<g2o::VertexSBAPointXYZ*>(opt.vertex(base + j))->estimate());
    endl_();

}

// BAI / POI: VertexPose with two cameras (SetParam), EdgeStereo / EdgeMono or the OnlyPose ones.
static void problemPose(int kind) {
    const bool onlyPose = (kind == 1);
    int nP = onlyPose ? 1 : 3 + (int)(urand() * 4);
    int nX = onlyPose ? 40 + (int)(urand() * 80) : 30 + (int)(urand() * 60);
    Cam c0 = makeCam(urand() < 0.6 ? 0 : 1), c1 = makeCam(c0.type);
    Eigen::Matrix3d Rbc0 = rrot(M_PI); Eigen::Vector3d tbc0 = rv3(0.1);
    Eigen::Matrix3d Rrl = rrot(0.03); Eigen::Vector3d trl(-0.11, urange(-0.005, 0.005), urange(-0.005, 0.005));
    Eigen::Matrix3d Rcb0 = Rbc0.transpose(); Eigen::Vector3d tcb0 = -Rcb0 * tbc0;
    Eigen::Matrix3d Rcb1 = Rrl * Rcb0; Eigen::Vector3d tcb1 = Rrl * tcb0 + trl;
    Eigen::Matrix3d Rbc1 = Rcb1.transpose(); Eigen::Vector3d tbc1 = -Rbc1 * tcb1;
    double bf = c0.p[0] * 0.11;

    g2o::SparseOptimizer opt;
    if (onlyPose) {
        auto* ls = new g2o::LinearSolverDense<g2o::BlockSolverX::PoseMatrixType>();
        opt.setAlgorithm(new g2o::OptimizationAlgorithmGaussNewton(new g2o::BlockSolverX(ls)));
    } else {
        auto* ls = new g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>();
        opt.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolverX(ls)));
    }
    tag(onlyPose ? "POI" : "BAI"); putCam(c0); putCam(c1);
    putM3(Rbc0); putV3(tbc0); putM3(Rbc1); putV3(tbc1); putD(bf);
    RigTruth P = makePath(nP);
    vector<Eigen::Matrix3d> Rcw0(nP); vector<Eigen::Vector3d> tcw0(nP);
    putI(nP);
    for (int i = 0; i < nP; i++) {
        Eigen::Matrix3d Rwb = P.Rwb[i]; Eigen::Vector3d twb = P.twb[i];
        Eigen::Matrix3d Rbw = Rwb.transpose(); Eigen::Vector3d tbw = -Rbw * twb;
        Rcw0[i] = Rcb0 * Rbw; tcw0[i] = Rcb0 * tbw + tcb0;
        // initial: perturbed body pose
        Eigen::Matrix3d Rwbi = Rwb * rrot(0.03); Eigen::Vector3d twbi = twb + rv3(0.08);
        Eigen::Matrix3d Rbwi = Rwbi.transpose(); Eigen::Vector3d tbwi = -Rbwi * twbi;
        vector<Eigen::Matrix3d> Rcw = {Rcb0 * Rbwi, Rcb1 * Rbwi}, Rbc = {Rbc0, Rbc1};
        vector<Eigen::Vector3d> tcw = {Rcb0 * tbwi + tcb0, Rcb1 * tbwi + tcb1}, tbc = {tbc0, tbc1};
        ImuCamPose p; p.SetParam(Rcw, tcw, Rbc, tbc, bf); p.pCamera = {c0.c, c1.c};
        auto* v = new VertexPose(); v->setEstimate(p); v->setId(i); v->setFixed(!onlyPose && i == 0);
        opt.addVertex(v);
        putI(i); putI(v->fixed() ? 1 : 0);
        for (int c = 0; c < 2; c++) { putM3(Rcw[c]); putV3(tcw[c]); }
    }
    vector<Eigen::Vector3d> Xtrue(nX);
    for (int j = 0; j < nX; j++) {
        int i = (int)(urand() * nP);
        Eigen::Vector3d Xc(urange(-0.6, 0.6), urange(-0.4, 0.4), 1); Xc *= urange(1, 12);
        Xtrue[j] = Rcw0[i].transpose() * (Xc - tcw0[i]);
    }
    const int base = nP;
    if (!onlyPose) {
        putI(nX);
        for (int j = 0; j < nX; j++) {
            Eigen::Vector3d X0 = Xtrue[j] + rv3(0.1);
            auto* v = new g2o::VertexSBAPointXYZ(); v->setEstimate(X0); v->setId(base + j); v->setMarginalized(true);
            opt.addVertex(v);
            putV3(X0);
        }
    }
    vector<g2o::OptimizableGraph::Edge*> edges;
    struct ER { int type, v0, v1; Eigen::Vector3d obs; double inf, del; Eigen::Vector3f xw; };
    vector<ER> ers;
    for (int i = 0; i < nP; i++) for (int j = 0; j < nX; j++) {
        Eigen::Matrix3d Rbw = P.Rwb[i].transpose(); Eigen::Vector3d tbw = -Rbw * P.twb[i];
        Eigen::Vector3d Xc0 = Rcb0 * (Rbw * Xtrue[j] + tbw) + tcb0;
        Eigen::Vector3d Xc1 = Rcb1 * (Rbw * Xtrue[j] + tbw) + tcb1;
        if (Xc0(2) < 0.2 || Xc1(2) < 0.2) continue;
        double r = urand();
        int type = r < 0.45 ? 0 : (r < 0.75 ? 1 : 2);   // 0 stereo, 1 mono cam 0, 2 mono cam 1
        bool outlier = urand() < 0.05;
        double noise = outlier ? 20 : 1;
        Eigen::Vector3d obs;
        if (type == 0) { Eigen::Vector2d uv = c0.c->project(Xc0); obs = Eigen::Vector3d(uv(0) + gauss() * noise, uv(1) + gauss() * noise, uv(0) - bf / Xc0(2) + gauss() * noise); }
        else if (type == 1) { Eigen::Vector2d uv = c0.c->project(Xc0); obs = Eigen::Vector3d(uv(0) + gauss() * noise, uv(1) + gauss() * noise, 0); }
        else { Eigen::Vector2d uv = c1.c->project(Xc1); obs = Eigen::Vector3d(uv(0) + gauss() * noise, uv(1) + gauss() * noise, 0); }
        ER er; er.type = type; er.v0 = base + j; er.v1 = i; er.obs = obs; er.inf = 1.0 / pow(1.2, 1.2 * (int)(urand() * 3));
        er.del = type == 0 ? sqrt(7.815) : sqrt(5.991); if (urand() < 0.1) er.del = 0;
        er.xw = (Xtrue[j] + rv3(0.02)).cast<float>();
        ers.push_back(er);
    }
    putI((long long)ers.size());
    for (const ER& er : ers) {
        g2o::OptimizableGraph::Edge* e = nullptr;
        if (!onlyPose) {
            if (er.type == 0) {
                auto* s = new EdgeStereo(0); s->setVertex(0, opt.vertex(er.v0)); s->setVertex(1, opt.vertex(er.v1));
                s->setMeasurement(er.obs); s->setInformation(Eigen::Matrix3d::Identity() * er.inf); e = s;
            } else {
                auto* s = new EdgeMono(er.type - 1); s->setVertex(0, opt.vertex(er.v0)); s->setVertex(1, opt.vertex(er.v1));
                s->setMeasurement(er.obs.head<2>()); s->setInformation(Eigen::Matrix2d::Identity() * er.inf); e = s;
            }
        } else {
            if (er.type == 0) {
                auto* s = new EdgeStereoOnlyPose(er.xw); s->setVertex(0, opt.vertex(0));
                s->setMeasurement(er.obs); s->setInformation(Eigen::Matrix3d::Identity() * er.inf); e = s;
            } else {
                auto* s = new EdgeMonoOnlyPose(er.xw, er.type - 1); s->setVertex(0, opt.vertex(0));
                s->setMeasurement(er.obs.head<2>()); s->setInformation(Eigen::Matrix2d::Identity() * er.inf); e = s;
            }
        }
        if (er.del > 0) { auto* rk = new g2o::RobustKernelHuber; e->setRobustKernel(rk); rk->setDelta(er.del); }
        opt.addEdge(e);
        edges.push_back(e);
        putI(er.type); putI(er.v0); putI(er.v1); putV3(er.obs); putD(er.inf); putD(er.del);
        if (onlyPose) for (int i = 0; i < 3; i++) putF(er.xw(i));
    }
    opt.initializeOptimization();
    opt.computeActiveErrors();
    double chiBefore = opt.activeRobustChi2();
    int its = opt.optimize(10);
    putResults(opt, chiBefore, its, edges);
    for (int i = 0; i < nP; i++) {
        const ImuCamPose& p = static_cast<VertexPose*>(opt.vertex(i))->estimate();
        putM3(p.Rwb); putV3(p.twb); putM3(p.Rcw[1]); putV3(p.tcw[1]);
    }
    if (!onlyPose) for (int j = 0; j < nX; j++) putV3(static_cast<g2o::VertexSBAPointXYZ*>(opt.vertex(base + j))->estimate());
    endl_();

}

static int modeBA(const char* path, int n) {
    gOut = fopen(path, "w");
    if (!gOut) { perror(path); return 2; }
    for (int k = 0; k < n; k++) {
        problemSE3(0);
        problemSE3(1);
        problemPose(0);
        problemPose(1);
    }
    fclose(gOut);
    return 0;
}

int main(int argc, char** argv) {
    if (argc >= 3 && strcmp(argv[1], "edges") == 0) return modeEdges(argv[2], argc >= 4 ? atoi(argv[3]) : 3000);
    if (argc >= 3 && strcmp(argv[1], "ba") == 0) return modeBA(argv[2], argc >= 4 ? atoi(argv[3]) : 50);
    fprintf(stderr, "usage: oracle edges <out.txt> [n] | oracle ba <out.txt> [n]\n");
    return 2;
}
