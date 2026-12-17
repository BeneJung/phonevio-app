//
//  oracle.cpp (scripts/oss_check/g2o-types)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "g2o-types"
//  (G2oTypes.swift, OptimizableTypes.swift, G2oStandardTypes.swift).
//
//  The C++ side of the check. It constructs the ORIGINAL ORB-SLAM3 / g2o vertex and edge types of the
//  C++ ORB-SLAM3 static library (~/.orbslam3-upstream/build/macos/liborbslam3.a, the code the app's iOS build
//  compiles), feeds them seeded random estimates and real data, and writes every input and every
//  result to a text file. main.swift (the Swift side) reads that file, rebuilds the same objects with
//  OrbSlamSwift from the same inputs and compares.
//
//  Modes:
//    oracle free <out.txt>
//        The double helpers of G2oTypes.cc (ExpSO3 both overloads, LogSO3, RightJacobianSO3,
//        InverseRightJacobianSO3 both overloads, Skew, NormalizeRotation<double>) on seeded inputs
//        around the branch points (|w| < 1e-5, angle near pi, noisy and non-orthogonal matrices);
//        the oplus of every vertex type (VertexSE3Expmap, VertexSBAPointXYZ, g2o::VertexSim3Expmap
//        and ORB_SLAM3::VertexSim3Expmap with and without _fix_scale, including the update[6] = 0
//        they write back, VertexVelocity, VertexGyroBias, VertexAccBias, VertexGDir, VertexScale)
//        over chains of seeded updates.
//    oracle rec <recording dir> <out.txt>
//        Reads <rec>/orbslam3.yaml with ORB_SLAM3::Settings (IMU_MONOCULAR): the real Pinhole camera
//        and the real IMU calibration (IMU::Calib as Tracking builds it). Reads <rec>/euroc like the
//        mono_inertial runner and forms the IMU measurements exactly as Tracking::PreintegrateIMU
//        does; integrates them into IMU::Preintegrated objects over 1 frame interval (frame to
//        frame) and over 10 intervals (keyframe to keyframe), and writes the measurements.
//        Then, with seeded states (the second keyframe's state is the first one propagated with
//        the real preintegrated deltas plus noise):
//          ImuCamPose from a Frame, from a KeyFrame, from (Rwc, twc, KeyFrame), SetParam, Project,
//          isDepthPositive; VertexPose (Update, with its NormalizeRotation counter) and
//          VertexPose4DoF (UpdateW with the DR reset) over chains of updates;
//          EdgeInertial (information from the constructor, computeError, linearizeOplus,
//          GetHessian, GetHessian2), EdgeInertialGS (information, error, Jacobians), EdgeGyroRW,
//          EdgeAccRW (error, Jacobians, GetHessian, GetHessian2), EdgeMonoOnlyPose (error,
//          isDepthPositive, Jacobian, GetHessian), the H of ConstraintPoseImu as
//          PoseInertialOptimizationLastFrame assembles it, ConstraintPoseImu's eigen-clamped H,
//          EdgePriorPoseImu (error, Jacobians, GetHessian), EdgePriorAcc, EdgePriorGyro;
//          EdgeMono, EdgeSE3ProjectXYZ, EdgeSE3ProjectXYZOnlyPose (analytic Jacobians),
//          EdgeSim3ProjectXYZ, EdgeInverseSim3ProjectXYZ, g2o::EdgeSim3 and Edge4DoF (numeric
//          Jacobians of the g2o BaseBinaryEdge template, with fixed vertices and _fix_scale);
//          chi2() of every edge.
//        Jacobians are taken through linearizeOplus(JacobianWorkspace&) as the optimiser calls it.
//
//  Output: one record per line, "<TAG> <values>", every float / double as its bit pattern in hex
//  (%08x / %016llx), so nothing is lost in printing. Matrices are written as "rows cols" and the
//  values row by row. Inputs come first in each record, then the results, in the order main.swift
//  reads them.
//  Build: build.sh next to this file. Run: run.sh.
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
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "Settings.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "G2oTypes.h"
#include "OptimizableTypes.h"
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_sba.h"
#include "Thirdparty/g2o/g2o/core/jacobian_workspace.h"
#include "System.h"

using namespace std;
using namespace ORB_SLAM3;
typedef Eigen::Matrix<double, 15, 15> Mat15;

// MARK: - output

static FILE* gOut = nullptr;
static void putF(float v) { uint32_t u; memcpy(&u, &v, 4); fprintf(gOut, " %08x", u); }
static void putD(double v) { uint64_t u; memcpy(&u, &v, 8); fprintf(gOut, " %016llx", (unsigned long long)u); }
static void putI(long long v) { fprintf(gOut, " %lld", v); }
static void tag(const char* t) { fprintf(gOut, "%s", t); }
static void endl_() { fprintf(gOut, "\n"); }

static void putM3(const Eigen::Matrix3d& M) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putD(M(r, c)); }
static void putV3(const Eigen::Vector3d& v) { for (int i = 0; i < 3; i++) putD(v(i)); }
static void putV3f(const Eigen::Vector3f& v) { for (int i = 0; i < 3; i++) putF(v(i)); }
static void putQ(const Eigen::Quaterniond& q) { putD(q.x()); putD(q.y()); putD(q.z()); putD(q.w()); }
static void putQf(const Eigen::Quaternionf& q) { putF(q.x()); putF(q.y()); putF(q.z()); putF(q.w()); }
template <typename M> static void putMX(const M& m) {
    putI(m.rows()); putI(m.cols());
    for (int r = 0; r < m.rows(); r++) for (int c = 0; c < m.cols(); c++) putD(m(r, c));
}
static void putBias(const IMU::Bias& b) { putF(b.bax); putF(b.bay); putF(b.baz); putF(b.bwx); putF(b.bwy); putF(b.bwz); }
template <int D> static void putErr(const Eigen::Matrix<double, D, 1>& e) { for (int i = 0; i < D; i++) putD(e(i)); }

// MARK: - seeded generator (inputs only; they are written to the file)

static uint64_t gRng = 0x2545F4914F6CDD1DULL;
static double urand() {  // xorshift64*, [0, 1)
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double urange(double a, double b) { return a + (b - a) * urand(); }
static Eigen::Vector3d rv3(double s) { return Eigen::Vector3d(urange(-s, s), urange(-s, s), urange(-s, s)); }
static Eigen::Vector3d rdir() {
    Eigen::Vector3d v;
    do { v = rv3(1); } while (v.norm() < 0.1 || v.norm() > 1);
    return v / v.norm();
}
static Eigen::Matrix3d rrot(double maxAngle) { return Sophus::SO3d::exp(rdir() * urange(0, maxAngle)).matrix(); }
static Eigen::Matrix3d rrotAny() { return Sophus::SO3d::exp(rdir() * urange(0, M_PI)).matrix(); }
static Eigen::Matrix3d spd3(double lo, double hi) {
    Eigen::Matrix3d R = rrotAny();
    Eigen::Vector3d d(urange(lo, hi), urange(lo, hi), urange(lo, hi));
    Eigen::Matrix3d M = R * d.asDiagonal() * R.transpose();
    return (M + M.transpose()) / 2;
}

// MARK: - free mode

static int modeFree() {
    // the helpers
    const double mags[] = {0, 1e-9, 1e-7, 3e-6, 9.999e-6, 1e-5, 1.0001e-5, 1e-4, 1e-3, 0.03, 0.3, 1, 2, 3, 3.1415, M_PI};
    for (int k = 0; k < 1600; k++) {
        double m = mags[k % 16] * urange(0.5, 1.0);
        if (k % 16 == 0) m = 0;
        Eigen::Vector3d w = rdir() * m;
        if (k % 37 == 5) w = Eigen::Vector3d(urange(-1e-6, 1e-6), 0, 0);
        // a rotation-like matrix: exact rotation, noisy, near pi, identity, general
        Eigen::Matrix3d R;
        int kind = k % 8;
        if (kind == 0) R = Eigen::Matrix3d::Identity();
        else if (kind == 1) R = rrotAny();
        else if (kind == 2) R = rrotAny() + Eigen::Matrix3d::NullaryExpr([] { return urange(-1e-7, 1e-7); });
        else if (kind == 3) R = rrotAny() + Eigen::Matrix3d::NullaryExpr([] { return urange(-1e-3, 1e-3); });
        else if (kind == 4) R = Sophus::SO3d::exp(rdir() * (M_PI - urange(0, 1e-3))).matrix();
        else if (kind == 5) R = Sophus::SO3d::exp(rdir() * urange(0, 2e-5)).matrix();
        else if (kind == 6) R = Eigen::Matrix3d::NullaryExpr([] { return urange(-2, 2); });
        else R = -rrotAny();
        tag("FREE"); putV3(w); putM3(R);
        putM3(ExpSO3(w[0], w[1], w[2])); putM3(ExpSO3(w));
        putV3(LogSO3(R)); putV3(LogSO3(ExpSO3(w)));
        putM3(RightJacobianSO3(w[0], w[1], w[2])); putM3(RightJacobianSO3(w));
        putM3(InverseRightJacobianSO3(w[0], w[1], w[2])); putM3(InverseRightJacobianSO3(w));
        putM3(Skew(w)); putM3(NormalizeRotation<double>(R));
        endl_();
    }

    // vertices: chains of updates
    const int K = 6;
    for (int k = 0; k < 200; k++) {
        double us = (k % 4 == 0) ? 1e-6 : (k % 4 == 1 ? 1e-2 : (k % 4 == 2 ? 0.3 : 1.5));
        {   // g2o::VertexSE3Expmap
            Eigen::Matrix3d R = rrotAny(); Eigen::Vector3d t = rv3(5);
            g2o::VertexSE3Expmap v; v.setEstimate(g2o::SE3Quat(R, t));
            tag("VSE3"); putM3(R); putV3(t); putQ(v.estimate().rotation()); putV3(v.estimate().translation());
            for (int i = 0; i < K; i++) {
                double u[6]; for (int j = 0; j < 6; j++) { u[j] = urange(-us, us); putD(u[j]); }
                v.oplus(u);
                putQ(v.estimate().rotation()); putV3(v.estimate().translation());
            }
            endl_();
        }
        {   // g2o::VertexSBAPointXYZ
            Eigen::Vector3d p = rv3(10);
            g2o::VertexSBAPointXYZ v; v.setEstimate(p);
            tag("VXYZ"); putV3(p);
            for (int i = 0; i < K; i++) {
                double u[3]; for (int j = 0; j < 3; j++) { u[j] = urange(-us, us); putD(u[j]); }
                v.oplus(u); putV3(v.estimate());
            }
            endl_();
        }
        for (int which = 0; which < 2; which++) {   // g2o::VertexSim3Expmap, ORB_SLAM3::VertexSim3Expmap
            Eigen::Matrix3d R = rrotAny(); Eigen::Vector3d t = rv3(5); double s = urange(0.2, 5);
            bool fix = (k % 3 == 0);
            g2o::Sim3 S(R, t, s);
            g2o::VertexSim3Expmap vg; ORB_SLAM3::VertexSim3Expmap vo;
            g2o::BaseVertex<7, g2o::Sim3>* v = which == 0 ? (g2o::BaseVertex<7, g2o::Sim3>*)&vg : (g2o::BaseVertex<7, g2o::Sim3>*)&vo;
            vg._fix_scale = fix; vo._fix_scale = fix;
            v->setEstimate(S);
            tag(which == 0 ? "VSIM3G" : "VSIM3O"); putM3(R); putV3(t); putD(s); putI(fix ? 1 : 0);
            putQ(v->estimate().rotation()); putV3(v->estimate().translation()); putD(v->estimate().scale());
            for (int i = 0; i < K; i++) {
                double u[7]; for (int j = 0; j < 7; j++) { u[j] = urange(-us, us); putD(u[j]); }
                v->oplus(u);
                putD(u[6]);
                putQ(v->estimate().rotation()); putV3(v->estimate().translation()); putD(v->estimate().scale());
            }
            endl_();
        }
        for (int which = 0; which < 3; which++) {   // VertexVelocity, VertexGyroBias, VertexAccBias
            Eigen::Vector3d p = rv3(2);
            VertexVelocity vv; VertexGyroBias vg; VertexAccBias va;
            g2o::BaseVertex<3, Eigen::Vector3d>* v = which == 0 ? (g2o::BaseVertex<3, Eigen::Vector3d>*)&vv
                : (which == 1 ? (g2o::BaseVertex<3, Eigen::Vector3d>*)&vg : (g2o::BaseVertex<3, Eigen::Vector3d>*)&va);
            v->setEstimate(p);
            tag(which == 0 ? "VVEL" : (which == 1 ? "VBG" : "VBA")); putV3(p);
            for (int i = 0; i < K; i++) {
                double u[3]; for (int j = 0; j < 3; j++) { u[j] = urange(-us, us); putD(u[j]); }
                v->oplus(u); putV3(v->estimate());
            }
            endl_();
        }
        {   // VertexGDir
            Eigen::Matrix3d R = rrotAny();
            VertexGDir v(R);
            tag("VGDIR"); putM3(R);
            for (int i = 0; i < K; i++) {
                double u[2]; for (int j = 0; j < 2; j++) { u[j] = urange(-us, us); putD(u[j]); }
                v.oplus(u); putM3(v.estimate().Rwg);
            }
            endl_();
        }
        {   // VertexScale
            double s0 = urange(0.1, 10);
            VertexScale v(s0);
            tag("VSCALE"); putD(s0);
            for (int i = 0; i < K; i++) {
                double u = urange(-us, us); putD(u);
                v.oplus(&u); putD(v.estimate());
            }
            endl_();
        }
    }
    return 0;
}

// MARK: - recording mode

static GeometricCamera* gCam = nullptr;
static IMU::Calib gCalib;
static g2o::JacobianWorkspace gWS;

// ImuCamPose with its fields set from a body pose (one camera, as in the monocular port).
static ImuCamPose makePose(const Eigen::Matrix3d& Rwb, const Eigen::Vector3d& twb) {
    ImuCamPose p;
    p.Rwb = Rwb; p.twb = twb;
    Eigen::Matrix3d Rcb = gCalib.mTcb.rotationMatrix().cast<double>();
    Eigen::Vector3d tcb = gCalib.mTcb.translation().cast<double>();
    Eigen::Vector3d tbc = gCalib.mTbc.translation().cast<double>();
    p.Rcb = {Rcb}; p.tcb = {tcb}; p.Rbc = {Rcb.transpose()}; p.tbc = {tbc};
    Eigen::Matrix3d Rbw = Rwb.transpose();
    p.Rcw = {Rcb * Rbw};
    p.tcw = {Rcb * (-Rbw * twb) + tcb};
    p.pCamera = {gCam};
    p.bf = 0;
    p.Rwb0 = Rwb; p.DR.setIdentity(); p.its = 0;
    return p;
}
static void putPoseIn(const ImuCamPose& p) {
    putM3(p.Rwb); putV3(p.twb); putM3(p.Rcw[0]); putV3(p.tcw[0]); putM3(p.Rcb[0]); putM3(p.Rbc[0]);
    putV3(p.tcb[0]); putV3(p.tbc[0]);
}
static void putPoseAll(const ImuCamPose& p) {
    putPoseIn(p); putD(p.bf); putM3(p.Rwb0); putM3(p.DR); putI(p.its);
}

// a random point seen by the pose's camera (5 % behind it) and an observation near its projection
static void randomObs(const ImuCamPose& p, Eigen::Vector3d& Xw, Eigen::Vector2d& obs) {
    double z = urange(0.3, 10);
    if (urand() < 0.05) z = -z;
    Eigen::Vector3d Xc(urange(-0.8, 0.8) * z, urange(-0.6, 0.6) * z, z);
    Xw = p.Rcw[0].transpose() * (Xc - p.tcw[0]);
    Eigen::Vector2d pr = gCam->project(Xc);
    obs = pr + Eigen::Vector2d(urange(-3, 3), urange(-3, 3));
}

struct Meas { Eigen::Vector3f a, w; float dt; };
struct PreInt { IMU::Preintegrated* p; IMU::Bias b0; vector<Meas> m; };

static void putPreint(int id, const PreInt& P) {
    tag("PREINT"); putI(id); putBias(P.b0); putI((long long)P.m.size());
    for (const Meas& m : P.m) { putV3f(m.a); putV3f(m.w); putF(m.dt); }
    // results (sanity of the Swift rebuild)
    putF(P.p->dT);
    for (int r = 0; r < 15; r++) for (int c = 0; c < 15; c++) putF(P.p->C(r, c));
    const Eigen::Matrix3f* J[5] = {&P.p->JRg, &P.p->JVg, &P.p->JVa, &P.p->JPg, &P.p->JPa};
    for (int k = 0; k < 5; k++) for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF((*J[k])(r, c));
    endl_();
}

// the optimiser's call: maps the Jacobians onto the workspace, then the edge's linearizeOplus()
static void linearize(g2o::OptimizableGraph::Edge* e) { e->linearizeOplus(gWS); }
// read access to the protected Jacobians of a BaseMultiEdge (pointer to member through a derived class)
template <int D, typename E> struct MultiJacobians : g2o::BaseMultiEdge<D, E> {
    static auto& get(g2o::BaseMultiEdge<D, E>* e) { return e->*(&MultiJacobians::_jacobianOplus); }
};
template <int D, typename E> static auto& MJ(g2o::BaseMultiEdge<D, E>* e) { return MultiJacobians<D, E>::get(e); }

// inertial edges and the priors built on them, for one preintegration and one seeded state
static void inertialCase(int pid, PreInt& P) {
    IMU::Preintegrated* pInt = P.p;
    const double dt = pInt->dT;
    const Eigen::Vector3d g(0, 0, -IMU::GRAVITY_VALUE);
    // states
    Eigen::Vector3d bg = Eigen::Vector3d(P.b0.bwx, P.b0.bwy, P.b0.bwz) + rv3(2e-3);
    Eigen::Vector3d ba = Eigen::Vector3d(P.b0.bax, P.b0.bay, P.b0.baz) + rv3(3e-2);
    IMU::Bias b((float)ba[0], (float)ba[1], (float)ba[2], (float)bg[0], (float)bg[1], (float)bg[2]);
    Eigen::Matrix3d dR = pInt->GetDeltaRotation(b).cast<double>();
    Eigen::Vector3d dV = pInt->GetDeltaVelocity(b).cast<double>();
    Eigen::Vector3d dP = pInt->GetDeltaPosition(b).cast<double>();
    Eigen::Matrix3d Rwb1 = rrotAny();
    Eigen::Vector3d twb1 = rv3(5), v1 = rv3(1.5);
    double nz = (urand() < 0.2) ? 0.0 : 1e-3;
    Eigen::Matrix3d Rwb2 = Rwb1 * dR * Sophus::SO3d::exp(rv3(nz)).matrix();
    Eigen::Vector3d v2 = v1 + g * dt + Rwb1 * dV + rv3(10 * nz);
    Eigen::Vector3d twb2 = twb1 + v1 * dt + 0.5 * g * dt * dt + Rwb1 * dP + rv3(nz);

    VertexPose VP1, VP2; VP1.setEstimate(makePose(Rwb1, twb1)); VP2.setEstimate(makePose(Rwb2, twb2));
    VertexVelocity VV1, VV2; VV1.setEstimate(v1); VV2.setEstimate(v2);
    VertexGyroBias VG; VG.setEstimate(bg);
    VertexAccBias VA; VA.setEstimate(ba);

    // EdgeInertial
    EdgeInertial* ei = new EdgeInertial(pInt);
    ei->setVertex(0, &VP1); ei->setVertex(1, &VV1); ei->setVertex(2, &VG); ei->setVertex(3, &VA);
    ei->setVertex(4, &VP2); ei->setVertex(5, &VV2);
    tag("EINERT"); putI(pid); putPoseIn(VP1.estimate()); putV3(v1); putV3(bg); putV3(ba); putPoseIn(VP2.estimate()); putV3(v2);
    putMX(ei->information());
    ei->computeError(); putErr<9>(ei->error()); putD(ei->chi2());
    linearize(ei);
    for (int i = 0; i < 6; i++) putMX(Eigen::MatrixXd(MJ<9, Vector9d>(ei)[i]));
    putMX(ei->GetHessian());
    Eigen::Matrix<double, 9, 9> H2 = ei->GetHessian2();
    putMX(H2);
    endl_();

    // EdgeInertialGS (gravity direction near the vertical, scale around 1)
    {
        VertexGDir VGDir(rrot(0.3));
        VertexScale VS(urange(0.5, 2.0));
        EdgeInertialGS* eg = new EdgeInertialGS(pInt);
        eg->setVertex(0, &VP1); eg->setVertex(1, &VV1); eg->setVertex(2, &VG); eg->setVertex(3, &VA);
        eg->setVertex(4, &VP2); eg->setVertex(5, &VV2); eg->setVertex(6, &VGDir); eg->setVertex(7, &VS);
        tag("EINERTGS"); putI(pid); putPoseIn(VP1.estimate()); putV3(v1); putV3(bg); putV3(ba); putPoseIn(VP2.estimate()); putV3(v2);
        putM3(VGDir.estimate().Rwg); putD(VS.estimate());
        putMX(eg->information());
        eg->computeError(); putErr<9>(eg->error()); putD(eg->chi2());
        putV3(eg->g);
        linearize(eg);
        for (int i = 0; i < 8; i++) putMX(Eigen::MatrixXd(MJ<9, Vector9d>(eg)[i]));
        endl_();
        delete eg;
    }

    // bias random walks (information as PoseInertialOptimizationLastFrame sets it) and the bias priors
    VertexGyroBias VG2; VG2.setEstimate(bg + rv3(1e-4));
    VertexAccBias VA2; VA2.setEstimate(ba + rv3(1e-3));
    EdgeGyroRW* egr = new EdgeGyroRW();
    egr->setVertex(0, &VG); egr->setVertex(1, &VG2);
    Eigen::Matrix3d InfoG = pInt->C.block<3, 3>(9, 9).cast<double>().inverse();
    egr->setInformation(InfoG);
    EdgeAccRW* ear = new EdgeAccRW();
    ear->setVertex(0, &VA); ear->setVertex(1, &VA2);
    Eigen::Matrix3d InfoA = pInt->C.block<3, 3>(12, 12).cast<double>().inverse();
    ear->setInformation(InfoA);
    tag("ERW"); putV3(VG2.estimate()); putV3(VA2.estimate()); putM3(InfoG); putM3(InfoA);
    egr->computeError(); putErr<3>(egr->error()); putD(egr->chi2());
    linearize(egr); putMX(Eigen::MatrixXd(egr->jacobianOplusXi())); putMX(Eigen::MatrixXd(egr->jacobianOplusXj()));
    putMX(egr->GetHessian()); Eigen::Matrix3d Hg2 = egr->GetHessian2(); putMX(Hg2);
    ear->computeError(); putErr<3>(ear->error()); putD(ear->chi2());
    linearize(ear); putMX(Eigen::MatrixXd(ear->jacobianOplusXi())); putMX(Eigen::MatrixXd(ear->jacobianOplusXj()));
    putMX(ear->GetHessian()); Eigen::Matrix3d Ha2 = ear->GetHessian2(); putMX(Ha2);
    endl_();

    // EdgeMonoOnlyPose on VP2 and the H that PoseInertialOptimizationLastFrame gives ConstraintPoseImu
    Mat15 H; H.setZero();
    H.block<9, 9>(0, 0) += ei->GetHessian2();
    H.block<3, 3>(9, 9) += egr->GetHessian2();
    H.block<3, 3>(12, 12) += ear->GetHessian2();
    int nMono = 1 + (int)(urand() * 4);
    tag("EMONOOP"); putI(nMono);
    for (int k = 0; k < nMono; k++) {
        Eigen::Vector3d Xw; Eigen::Vector2d obs;
        randomObs(VP2.estimate(), Xw, obs);
        Eigen::Vector3f Xwf = Xw.cast<float>();
        double invSigma2 = 1.0 / pow(1.2, 2 * (int)(urand() * 8));
        EdgeMonoOnlyPose* e = new EdgeMonoOnlyPose(Xwf);
        e->setVertex(0, &VP2); e->setMeasurement(obs); e->setInformation(Eigen::Matrix2d::Identity() * invSigma2);
        putV3f(Xwf); putD(obs[0]); putD(obs[1]); putD(invSigma2);
        e->computeError(); putD(e->error()[0]); putD(e->error()[1]); putD(e->chi2()); putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
        Eigen::Matrix<double, 6, 6> He = e->GetHessian();
        putMX(He);
        H.block<6, 6>(0, 0) += He;
        delete e;
    }
    endl_();

    // ConstraintPoseImu and EdgePriorPoseImu; two variants of H: the full one and a rank-deficient one
    for (int variant = 0; variant < 2; variant++) {
        Mat15 Hin = H;
        if (variant == 1) { Hin.block<9, 9>(0, 0).setZero(); Hin.block<6, 6>(0, 0) += ei->GetHessian2().block<6, 6>(0, 0) * 1e-6; }
        ConstraintPoseImu* cp = new ConstraintPoseImu(VP2.estimate().Rwb, VP2.estimate().twb, VV2.estimate(), VG.estimate(), VA.estimate(), Hin);
        VertexPose VP; VP.setEstimate(makePose(Rwb2 * Sophus::SO3d::exp(rv3(1e-3)).matrix(), twb2 + rv3(1e-2)));
        VertexVelocity VV; VV.setEstimate(v2 + rv3(1e-2));
        VertexGyroBias VGp; VGp.setEstimate(bg + rv3(1e-4));
        VertexAccBias VAp; VAp.setEstimate(ba + rv3(1e-3));
        EdgePriorPoseImu* ep = new EdgePriorPoseImu(cp);
        ep->setVertex(0, &VP); ep->setVertex(1, &VV); ep->setVertex(2, &VGp); ep->setVertex(3, &VAp);
        tag("EPRIOR"); putI(variant); putMX(Hin);
        putM3(cp->Rwb); putV3(cp->twb); putV3(cp->vwb); putV3(cp->bg); putV3(cp->ba);
        putMX(cp->H);
        putPoseIn(VP.estimate()); putV3(VV.estimate()); putV3(VGp.estimate()); putV3(VAp.estimate());
        ep->computeError(); putErr<15>(ep->error()); putD(ep->chi2());
        linearize(ep);
        for (int i = 0; i < 4; i++) putMX(Eigen::MatrixXd(MJ<15, Vector15d>(ep)[i]));
        putMX(ep->GetHessian());
        endl_();
        delete ep; delete cp;
    }

    // bias priors
    {
        Eigen::Vector3f bpa = (ba + rv3(1e-2)).cast<float>(), bpg = (bg + rv3(1e-3)).cast<float>();
        EdgePriorAcc* epa = new EdgePriorAcc(bpa);
        epa->setVertex(0, &VA); epa->setInformation(spd3(1e2, 1e5));
        EdgePriorGyro* epg = new EdgePriorGyro(bpg);
        epg->setVertex(0, &VG); epg->setInformation(spd3(1e2, 1e5));
        tag("EPRIORB"); putV3f(bpa); putV3f(bpg); putM3(epa->information()); putM3(epg->information());
        epa->computeError(); putErr<3>(epa->error()); putD(epa->chi2());
        linearize(epa); putMX(Eigen::MatrixXd(epa->jacobianOplusXi()));
        epg->computeError(); putErr<3>(epg->error()); putD(epg->chi2());
        linearize(epg); putMX(Eigen::MatrixXd(epg->jacobianOplusXi()));
        endl_();
        delete epa; delete epg;
    }
    delete egr; delete ear; delete ei;
}

static int modeRec(const string& rec) {
    string yaml = rec + "/orbslam3.yaml", root = rec + "/euroc";
    Settings settings(yaml, System::IMU_MONOCULAR);
    gCam = settings.camera1();
    float Ng = settings.noiseGyro(), Na = settings.noiseAcc(), Ngw = settings.gyroWalk(), Naw = settings.accWalk();
    const float sf = sqrt(settings.imuFrequency());
    gCalib = IMU::Calib(settings.Tbc(), Ng * sf, Na * sf, Ngw / sf, Naw / sf);
    gWS.updateSize(8, 15 * 15);
    gWS.allocate();

    tag("CAM"); putI(gCam->size()); for (size_t i = 0; i < gCam->size(); i++) putF(gCam->getParameter((int)i));
    { Eigen::Matrix4f m = gCalib.mTcb.matrix(); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putF(m(r, c)); }
    endl_();

    // MARK: IMU of the recording, as Tracking::PreintegrateIMU forms it
    vector<long long> stamps;
    { ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    vector<vector<double>> imu;
    {
        ifstream f(root + "/mav0/imu0/data.csv");
        string line;
        while (getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            replace(line.begin(), line.end(), ',', ' ');
            stringstream ss(line);
            double t, gx, gy, gz, ax, ay, az;
            ss >> t >> gx >> gy >> gz >> ax >> ay >> az;
            imu.push_back({t * 1e-9, ax, ay, az, gx, gy, gz});
        }
    }
    if (stamps.empty() || imu.empty()) { fprintf(stderr, "no frames or IMU in %s\n", root.c_str()); return 1; }

    const double mImuPer = 0.001;
    deque<IMU::Point> mlQueueImuData;
    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;

    vector<PreInt> pres;          // the preintegrations under test
    const int nFramePre = 6, nKFPre = 6, kfLen = 10;
    int nFrameDone = 0, nKFDone = 0, kfCount = 0;
    IMU::Bias bKF(0.04f + (float)urange(-0.01, 0.01), -0.02f, 0.07f, 0.002f, -0.003f, 0.001f);
    PreInt cur{new IMU::Preintegrated(bKF, gCalib), bKF, {}};
    double prevT = stamps[0] * 1e-9;
    int interval = 0;
    for (size_t k = 0; k < stamps.size() && (nFrameDone < nFramePre || nKFDone < nKFPre); ++k) {
        double t = stamps[k] * 1e-9;
        if (k > 0) {
            while (next < imu.size() && imu[next][0] <= t) {
                const vector<double>& s = imu[next];
                mlQueueImuData.push_back(IMU::Point((float)s[1], (float)s[2], (float)s[3], (float)s[4], (float)s[5], (float)s[6], s[0]));
                ++next;
            }
        }
        if (k == 0) { prevT = t; continue; }
        vector<IMU::Point> mv;
        if (mlQueueImuData.empty()) { prevT = t; continue; }
        while (true) {
            if (!mlQueueImuData.empty()) {
                IMU::Point* m = &mlQueueImuData.front();
                if (m->t < prevT - mImuPer) mlQueueImuData.pop_front();
                else if (m->t < t - mImuPer) { mv.push_back(*m); mlQueueImuData.pop_front(); }
                else { mv.push_back(*m); break; }
            } else break;
        }
        const int n = (int)mv.size() - 1;
        if (n <= 0) { prevT = t; continue; }
        IMU::Bias bF((float)urange(-0.05, 0.05), (float)urange(-0.05, 0.05), (float)urange(-0.05, 0.05),
                     (float)urange(-0.003, 0.003), (float)urange(-0.003, 0.003), (float)urange(-0.003, 0.003));
        PreInt fr{new IMU::Preintegrated(bF, gCalib), bF, {}};
        for (int i = 0; i < n; i++) {
            float tstep;
            Eigen::Vector3f acc, angVel;
            if ((i == 0) && (i < (n - 1))) {
                float tab = mv[i + 1].t - mv[i].t;
                float tini = mv[i].t - prevT;
                acc = (mv[i].a + mv[i + 1].a - (mv[i + 1].a - mv[i].a) * (tini / tab)) * 0.5f;
                angVel = (mv[i].w + mv[i + 1].w - (mv[i + 1].w - mv[i].w) * (tini / tab)) * 0.5f;
                tstep = mv[i + 1].t - prevT;
            } else if (i < (n - 1)) {
                acc = (mv[i].a + mv[i + 1].a) * 0.5f;
                angVel = (mv[i].w + mv[i + 1].w) * 0.5f;
                tstep = mv[i + 1].t - mv[i].t;
            } else if ((i > 0) && (i == (n - 1))) {
                float tab = mv[i + 1].t - mv[i].t;
                float tend = mv[i + 1].t - t;
                acc = (mv[i].a + mv[i + 1].a - (mv[i + 1].a - mv[i].a) * (tend / tab)) * 0.5f;
                angVel = (mv[i].w + mv[i + 1].w - (mv[i + 1].w - mv[i].w) * (tend / tab)) * 0.5f;
                tstep = t - mv[i].t;
            } else {
                acc = mv[i].a;
                angVel = mv[i].w;
                tstep = t - prevT;
            }
            fr.p->IntegrateNewMeasurement(acc, angVel, tstep); fr.m.push_back({acc, angVel, tstep});
            cur.p->IntegrateNewMeasurement(acc, angVel, tstep); cur.m.push_back({acc, angVel, tstep});
        }
        interval++;
        if (nFrameDone < nFramePre && interval % 7 == 3) { pres.push_back(fr); nFrameDone++; } else delete fr.p;
        if (++kfCount == kfLen) {
            if (nKFDone < nKFPre) { pres.push_back(cur); nKFDone++; } else delete cur.p;
            cur = PreInt{new IMU::Preintegrated(bKF, gCalib), bKF, {}};
            kfCount = 0;
        }
        prevT = t;
    }
    for (size_t i = 0; i < pres.size(); i++) {
        putPreint((int)i, pres[i]);
        for (int c = 0; c < 4; c++) inertialCase((int)i, pres[i]);
    }

    // MARK: ImuCamPose from Frame / KeyFrame, VertexPose, VertexPose4DoF
    KeyFrame* kfBase = new KeyFrame();
    kfBase->mImuCalib = gCalib; kfBase->mpCamera = gCam; kfBase->mpCamera2 = nullptr; kfBase->mpImuPreintegrated = nullptr;
    for (int k = 0; k < 40; k++) {
        Sophus::SE3f Tcw(Sophus::SO3f::exp(rdir().cast<float>() * (float)urange(0, M_PI)), rv3(4).cast<float>());
        Eigen::Vector3f v = rv3(2).cast<float>();
        IMU::Bias b((float)urange(-0.1, 0.1), (float)urange(-0.1, 0.1), (float)urange(-0.1, 0.1),
                    (float)urange(-0.01, 0.01), (float)urange(-0.01, 0.01), (float)urange(-0.01, 0.01));
        float bf = (k % 2) ? (float)urange(0, 50) : 0.0f;
        // Frame
        Frame* F = new Frame();
        F->mImuCalib = gCalib; F->mpCamera = gCam; F->mpCamera2 = nullptr; F->mbf = bf;
        F->SetPose(Tcw); F->SetVelocity(v); F->mImuBias = b;
        tag("POSEF"); putQf(Tcw.unit_quaternion()); putV3f(Tcw.translation()); putV3f(v); putBias(b); putF(bf);
        VertexPose VP(F);
        VertexVelocity VV(F); VertexGyroBias VG(F); VertexAccBias VA(F);
        putPoseAll(VP.estimate()); putV3(VV.estimate()); putV3(VG.estimate()); putV3(VA.estimate());
        for (int i = 0; i < 4; i++) {   // Project / isDepthPositive
            Eigen::Vector3d Xw; Eigen::Vector2d obs; randomObs(VP.estimate(), Xw, obs);
            putV3(Xw); Eigen::Vector2d pr = VP.estimate().Project(Xw); putD(pr[0]); putD(pr[1]);
            putI(VP.estimate().isDepthPositive(Xw) ? 1 : 0);
        }
        double us = (k % 3 == 0) ? 1e-6 : (k % 3 == 1 ? 1e-2 : 0.5);
        for (int i = 0; i < 8; i++) {
            double u[6]; for (int j = 0; j < 6; j++) { u[j] = urange(-us, us); putD(u[j]); }
            VP.oplus(u);
            const ImuCamPose& p = VP.estimate();
            putM3(p.Rwb); putV3(p.twb); putM3(p.Rcw[0]); putV3(p.tcw[0]); putI(p.its);
        }
        endl_();
        delete F;

        // KeyFrame (mbf is 0 in the default constructor)
        KeyFrame* KF = new KeyFrame();
        KF->mImuCalib = gCalib; KF->mpCamera = gCam; KF->mpCamera2 = nullptr; KF->mpImuPreintegrated = nullptr;
        KF->SetPose(Tcw); KF->SetVelocity(v); KF->SetNewBias(b);
        tag("POSEKF"); putQf(Tcw.unit_quaternion()); putV3f(Tcw.translation()); putV3f(v); putBias(b);
        VertexPose VPk(KF);
        VertexVelocity VVk(KF); VertexGyroBias VGk(KF); VertexAccBias VAk(KF);
        putPoseAll(VPk.estimate()); putV3(VVk.estimate()); putV3(VGk.estimate()); putV3(VAk.estimate());
        // ImuCamPose(Rwc, twc, KF) and VertexPose4DoF
        Eigen::Matrix3d Rwc = rrotAny(); Eigen::Vector3d twc = rv3(5);
        putM3(Rwc); putV3(twc);
        VertexPose4DoF V4(Rwc, twc, KF);
        putPoseAll(V4.estimate());
        for (int i = 0; i < 12; i++) {
            double u[4]; for (int j = 0; j < 4; j++) { u[j] = urange(-us, us); putD(u[j]); }
            V4.oplus(u);
            const ImuCamPose& p = V4.estimate();
            putM3(p.Rwb); putV3(p.twb); putM3(p.Rcw[0]); putV3(p.tcw[0]); putM3(p.DR); putI(p.its);
        }
        endl_();
        delete KF;

        // SetParam
        {
            ImuCamPose p;
            std::vector<Eigen::Matrix3d> Rcw = {rrotAny()}, Rbc = {rrotAny()};
            std::vector<Eigen::Vector3d> tcw = {rv3(5)}, tbc = {rv3(0.2)};
            double bfp = urange(0, 50);
            p.SetParam(Rcw, tcw, Rbc, tbc, bfp);
            tag("SETPARAM"); putM3(Rcw[0]); putV3(tcw[0]); putM3(Rbc[0]); putV3(tbc[0]); putD(bfp);
            putM3(p.Rcb[0]); putV3(p.tcb[0]); putM3(p.Rwb); putV3(p.twb); putD(p.bf);
            endl_();
        }
    }

    // MARK: visual edges
    for (int k = 0; k < 300; k++) {
        double invSigma2 = 1.0 / pow(1.2, 2 * (int)(urand() * 8));
        Eigen::Matrix2d info = Eigen::Matrix2d::Identity() * invSigma2;
        // EdgeMono
        {
            ImuCamPose p = makePose(rrotAny(), rv3(5));
            VertexPose VP; VP.setEstimate(p);
            Eigen::Vector3d Xw; Eigen::Vector2d obs; randomObs(p, Xw, obs);
            g2o::VertexSBAPointXYZ VPt; VPt.setEstimate(Xw);
            EdgeMono* e = new EdgeMono(0);
            e->setVertex(0, &VPt); e->setVertex(1, &VP); e->setMeasurement(obs); e->setInformation(info);
            tag("EMONO"); putPoseIn(p); putV3(Xw); putD(obs[0]); putD(obs[1]); putD(invSigma2);
            e->computeError(); putD(e->error()[0]); putD(e->error()[1]); putD(e->chi2()); putI(e->isDepthPositive() ? 1 : 0);
            linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
            endl_();
            delete e;
        }
        // EdgeSE3ProjectXYZ / EdgeSE3ProjectXYZOnlyPose
        {
            ImuCamPose p = makePose(rrotAny(), rv3(5));
            Eigen::Vector3d Xw; Eigen::Vector2d obs; randomObs(p, Xw, obs);
            Eigen::Matrix3d R = p.Rcw[0]; Eigen::Vector3d t = p.tcw[0];
            g2o::VertexSE3Expmap VS; VS.setEstimate(g2o::SE3Quat(R, t));
            g2o::VertexSBAPointXYZ VPt; VPt.setEstimate(Xw);
            EdgeSE3ProjectXYZ* e = new EdgeSE3ProjectXYZ();
            e->setVertex(0, &VPt); e->setVertex(1, &VS); e->setMeasurement(obs); e->setInformation(info); e->pCamera = gCam;
            tag("ESE3P"); putM3(R); putV3(t); putV3(Xw); putD(obs[0]); putD(obs[1]); putD(invSigma2);
            e->computeError(); putD(e->error()[0]); putD(e->error()[1]); putD(e->chi2()); putI(e->isDepthPositive() ? 1 : 0);
            linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
            EdgeSE3ProjectXYZOnlyPose* e2 = new EdgeSE3ProjectXYZOnlyPose();
            e2->setVertex(0, &VS); e2->setMeasurement(obs); e2->setInformation(info); e2->pCamera = gCam; e2->Xw = Xw;
            e2->computeError(); putD(e2->error()[0]); putD(e2->error()[1]); putD(e2->chi2()); putI(e2->isDepthPositive() ? 1 : 0);
            linearize(e2); putMX(Eigen::MatrixXd(e2->jacobianOplusXi()));
            endl_();
            delete e; delete e2;
        }
    }
    // Sim3 projection edges (OptimizeSim3), g2o::EdgeSim3 (essential graph), Edge4DoF
    for (int k = 0; k < 200; k++) {
        double invSigma2 = 1.0 / pow(1.2, 2 * (int)(urand() * 8));
        Eigen::Matrix2d info = Eigen::Matrix2d::Identity() * invSigma2;
        {
            Eigen::Matrix3d R = rrot(0.5); Eigen::Vector3d t = rv3(1); double s = urange(0.5, 2);
            bool fix = (k % 2 == 0), ptFixed = (k % 3 != 0);
            ORB_SLAM3::VertexSim3Expmap VS; VS.setEstimate(g2o::Sim3(R, t, s)); VS._fix_scale = fix;
            VS.pCamera1 = gCam; VS.pCamera2 = gCam;
            double z = urange(0.5, 8);
            Eigen::Vector3d X2(urange(-0.7, 0.7) * z, urange(-0.5, 0.5) * z, z);   // point in camera 2
            g2o::VertexSBAPointXYZ VP2; VP2.setEstimate(X2); VP2.setFixed(ptFixed);
            Eigen::Vector3d X1 = VS.estimate().map(X2);
            Eigen::Vector3d X1b(urange(-0.7, 0.7) * z, urange(-0.5, 0.5) * z, z);  // point in camera 1
            g2o::VertexSBAPointXYZ VP1; VP1.setEstimate(X1b); VP1.setFixed(ptFixed);
            Eigen::Vector2d obs1 = gCam->project(X1) + Eigen::Vector2d(urange(-2, 2), urange(-2, 2));
            Eigen::Vector2d obs2 = gCam->project(VS.estimate().inverse().map(X1b)) + Eigen::Vector2d(urange(-2, 2), urange(-2, 2));
            EdgeSim3ProjectXYZ* e12 = new EdgeSim3ProjectXYZ();
            e12->setVertex(0, &VP2); e12->setVertex(1, &VS); e12->setMeasurement(obs1); e12->setInformation(info);
            EdgeInverseSim3ProjectXYZ* e21 = new EdgeInverseSim3ProjectXYZ();
            e21->setVertex(0, &VP1); e21->setVertex(1, &VS); e21->setMeasurement(obs2); e21->setInformation(info);
            tag("ESIM3P"); putM3(R); putV3(t); putD(s); putI(fix ? 1 : 0); putI(ptFixed ? 1 : 0);
            putV3(X2); putV3(X1b); putD(obs1[0]); putD(obs1[1]); putD(obs2[0]); putD(obs2[1]); putD(invSigma2);
            e12->computeError(); putD(e12->error()[0]); putD(e12->error()[1]); putD(e12->chi2());
            linearize(e12); if (!ptFixed) putMX(Eigen::MatrixXd(e12->jacobianOplusXi())); putMX(Eigen::MatrixXd(e12->jacobianOplusXj()));
            e21->computeError(); putD(e21->error()[0]); putD(e21->error()[1]); putD(e21->chi2());
            linearize(e21); if (!ptFixed) putMX(Eigen::MatrixXd(e21->jacobianOplusXi())); putMX(Eigen::MatrixXd(e21->jacobianOplusXj()));
            endl_();
            delete e12; delete e21;
        }
        {
            Eigen::Matrix3d R1 = rrotAny(), R2 = rrotAny(); Eigen::Vector3d t1 = rv3(5), t2 = rv3(5);
            double s1 = urange(0.5, 2), s2 = urange(0.5, 2);
            bool fix1 = (k % 2 == 0), fix2 = (k % 4 == 1), fixed1 = (k % 5 == 0);
            g2o::VertexSim3Expmap V1, V2;
            V1.setEstimate(g2o::Sim3(R1, t1, s1)); V1._fix_scale = fix1; V1.setFixed(fixed1);
            V2.setEstimate(g2o::Sim3(R2, t2, s2)); V2._fix_scale = fix2;
            // measurement near v2 * v1^-1 (the relative Sim3 the essential graph stores)
            g2o::Sim3 S12 = V2.estimate() * V1.estimate().inverse();
            Eigen::Matrix3d Rm = S12.rotation().toRotationMatrix() * rrot(0.05);
            Eigen::Vector3d tm = S12.translation() + rv3(0.05);
            double sm = S12.scale() * urange(0.95, 1.05);
            if (k % 7 == 3) { Rm = rrotAny(); }
            g2o::EdgeSim3* e = new g2o::EdgeSim3();
            e->setVertex(0, &V1); e->setVertex(1, &V2); e->setMeasurement(g2o::Sim3(Rm, tm, sm));
            Eigen::Matrix<double, 7, 7> I7 = Eigen::Matrix<double, 7, 7>::Identity();
            for (int i = 0; i < 7; i++) I7(i, i) = urange(0.5, 100);
            e->setInformation(I7);
            tag("ESIM3"); putM3(R1); putV3(t1); putD(s1); putI(fix1); putI(fixed1); putM3(R2); putV3(t2); putD(s2); putI(fix2);
            putM3(Rm); putV3(tm); putD(sm); for (int i = 0; i < 7; i++) putD(I7(i, i));
            e->computeError(); putErr<7>(e->error()); putD(e->chi2());
            linearize(e); if (!fixed1) putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
            endl_();
            delete e;
        }
        if (k < 150) {
            Eigen::Matrix3d Rwc1 = rrotAny(), Rwc2 = rrotAny(); Eigen::Vector3d twc1 = rv3(5), twc2 = rv3(5);
            bool fixed1 = (k % 4 == 0);
            VertexPose4DoF V1(Rwc1, twc1, kfBase), V2(Rwc2, twc2, kfBase);
            V1.setFixed(fixed1);
            // dTij near Tcw_i * Twc_j
            Eigen::Matrix4d Ti = Eigen::Matrix4d::Identity(), Tj = Eigen::Matrix4d::Identity();
            Ti.block<3, 3>(0, 0) = V1.estimate().Rcw[0]; Ti.block<3, 1>(0, 3) = V1.estimate().tcw[0];
            Tj.block<3, 3>(0, 0) = V2.estimate().Rcw[0]; Tj.block<3, 1>(0, 3) = V2.estimate().tcw[0];
            Eigen::Matrix4d dT = Ti * Tj.inverse();
            dT.block<3, 3>(0, 0) = dT.block<3, 3>(0, 0) * rrot(0.05);
            dT.block<3, 1>(0, 3) += rv3(0.1);
            Edge4DoF* e = new Edge4DoF(dT);
            e->setVertex(0, &V1); e->setVertex(1, &V2);
            Eigen::Matrix<double, 6, 6> I6 = Eigen::Matrix<double, 6, 6>::Identity();
            for (int i = 0; i < 6; i++) I6(i, i) = urange(0.5, 100);
            e->setInformation(I6);
            tag("E4DOF"); putM3(Rwc1); putV3(twc1); putI(fixed1); putM3(Rwc2); putV3(twc2);
            for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putD(dT(r, c));
            for (int i = 0; i < 6; i++) putD(I6(i, i));
            e->computeError(); putErr<6>(e->error()); putD(e->chi2());
            linearize(e); if (!fixed1) putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
            endl_();
            delete e;
        }
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: oracle free <out> | rec <recording dir> <out>\n");
        return 2;
    }
    string mode = argv[1];
    const char* out = mode == "rec" ? (argc > 3 ? argv[3] : nullptr) : argv[2];
    if (!out) { fprintf(stderr, "missing output\n"); return 2; }
    gOut = fopen(out, "w");
    if (!gOut) { perror(out); return 1; }
    int r = 1;
    if (mode == "free") r = modeFree();
    else if (mode == "rec") r = modeRec(argv[2]);
    fclose(gOut);
    return r;
}
