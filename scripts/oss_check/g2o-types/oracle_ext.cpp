//
//  oracle_ext.cpp (scripts/oss_check/g2o-types)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "g2o-types", the
//  extension part (OrbSlamSwift/README.md E1, E2, E5: stereo, two-camera and ...ToBody types) ON REAL DATA.
//
//  The C++ side. It uses the ORIGINAL ORB-SLAM3 and g2o classes of the C++ ORB-SLAM3 static library
//  (~/.orbslam3-upstream/build/macos/liborbslam3.a) and real stereo data:
//    EuRoC MH_01_easy and V1_01_easy (Pinhole, rectified with Settings' maps, IMU_STEREO settings
//      Examples/Stereo-Inertial/EuRoC.yaml), images prepared as System::TrackStereo does;
//    TUM-VI room1_512 (KannalaBrandt8, two cameras, Examples/Stereo-Inertial/TUM-VI.yaml), images
//      read in grey + CLAHE(3, 8x8) as stereo_inertial_tum_vi.cc does.
//  For each sequence a few windows of 5 frames (offsets 0, 3, 6, 9, 12) are taken. The C++ Frame
//  constructors (stereo / two-camera, with the IMU calibration Tracking builds) give the keypoints,
//  their octaves, the right coordinates / right keypoints and the stereo points. The frame poses are
//  those of the C++ reference run stereo_inertial_<seq>/run1 (Twb of f_*.txt; Tcw = (Twb Tbc)^-1).
//  The points are the anchor frame's stereo points (UnprojectStereo / UnprojectStereoFishEye, stored
//  as float like MapPoint::GetWorldPos); an observation in a later frame is the keypoint found near
//  the point's projection with the smallest descriptor distance (<= ORBmatcher::TH_LOW). So the
//  measurements, information matrices (mvInvLevelSigma2 of the octave), Huber thresholds, camera
//  models, bf, Tbc and Trl are those ORB-SLAM3 itself would use; the residuals are real.
//
//    oracle_ext <outdir> [windows per sequence (default 3)]
//
//  writes
//    <outdir>/real_edges.txt  records in the format of scripts/stereo_edges_check (oracle.cpp there):
//        CAM2 (ImuCamPose(Frame*) of the real Frame with two cameras, then one VertexPose oplus),
//        VST / VSTP / VMO / VMOP (EdgeStereo, EdgeStereoOnlyPose + GetHessian, EdgeMono(cam_idx),
//        EdgeMonoOnlyPose(cam_idx) + GetHessian), TB / TBP (EdgeSE3ProjectXYZToBody,
//        EdgeSE3ProjectXYZOnlyPoseToBody with mTrl as Optimizer.cc builds it), SS / SSP
//        (g2o::EdgeStereoSE3ProjectXYZ, ...OnlyPose with the frame's float fx, fy, cx, cy, mbf).
//        EuRoC frames have no second camera in ORB-SLAM3; their CAM2 record adds the rectified right
//        camera (same Pinhole, Trl = (I, (-b, 0, 0))) so that EdgeMono(1) is evaluated on the real
//        right coordinate (uR, v) as well.
//    <outdir>/real_ba.txt     BA6 / PO / BAI / POI problems in the same format, built from the
//        windows (poses perturbed by 0.3 deg / 1 cm from the reference, the anchor fixed; points
//        the anchor's stereo points; real observations, Huber deltas sqrt(5.991) / sqrt(7.815)).
//    <outdir>/real_camf.txt   CAMF records, read by main.swift (mode "camf") of this folder:
//        ImuCamPose(Frame*) and ImuCamPose(KeyFrame*) (KeyFrame(Frame&, Map*, nullptr)) of the real
//        frames, one camera (EuRoC as ORB-SLAM3 runs it) and two cameras (TUM-VI; EuRoC with the
//        rectified right camera), with every field; then Project, ProjectStereo and isDepthPositive
//        for camera 0 and 1 on real points, and VertexPose oplus (both cameras) over three updates.
//  Values are written as bit patterns in hex (%08x float, %016llx double), integers in decimal.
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
#include <cstddef>
#include <string>
#include <vector>
#include <fstream>
#include <algorithm>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <boost/serialization/serialization.hpp>
#include <boost/serialization/vector.hpp>
#include <pangolin/pangolin.h>
// mTrl of Frame and KeyFrame is not public; the class layout does not depend on access specifiers.
#define private public
#define protected public
#include "Frame.h"
#include "KeyFrame.h"
#include "Map.h"
#include "Settings.h"
#include "System.h"
#include "ORBextractor.h"
#include "ORBmatcher.h"
#include "ImuTypes.h"
#include "G2oTypes.h"
#include "OptimizableTypes.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#undef private
#undef protected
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

// MARK: - output (the stereo_edges_check conventions)

static FILE* gOut = nullptr;
static void putF(float v) { uint32_t u; memcpy(&u, &v, 4); fprintf(gOut, " %08x", u); }
static void putD(double v) { uint64_t u; memcpy(&u, &v, 8); fprintf(gOut, " %016llx", (unsigned long long)u); }
static void putI(long long v) { fprintf(gOut, " %lld", v); }
static void tag(const char* t) { fprintf(gOut, "%s", t); }
static void endl_() { fprintf(gOut, "\n"); }
static void putM3(const Eigen::Matrix3d& M) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putD(M(r, c)); }
static void putV3(const Eigen::Vector3d& v) { for (int i = 0; i < 3; i++) putD(v(i)); }
template <typename M> static void putMX(const M& m) {
    putI(m.rows()); putI(m.cols());
    for (int r = 0; r < m.rows(); r++) for (int c = 0; c < m.cols(); c++) putD(m(r, c));
}
// SE3f as stored: unit quaternion x, y, z, w and translation (floats); the Swift side sets the
// quaternion without normalising (readTcw of main.swift)
static void putSE3fStored(const Sophus::SE3f& T) {
    const Eigen::Quaternionf& q = T.unit_quaternion();
    putF(q.x()); putF(q.y()); putF(q.z()); putF(q.w());
    for (int i = 0; i < 3; i++) putF(T.translation()(i));
}

// MARK: - seeded generator (perturbations and choices only; every input is written)

static uint64_t gRng = 0x2545F4914F6CDD1DULL;
static double urand() {
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double urange(double a, double b) { return a + (b - a) * urand(); }
static Eigen::Vector3d rv3(double s) { return Eigen::Vector3d(urange(-s, s), urange(-s, s), urange(-s, s)); }
static Eigen::Matrix3d rrot(double maxAngle) {
    Eigen::Vector3d v; do { v = rv3(1); } while (v.norm() < 0.1 || v.norm() > 1);
    return Sophus::SO3d::exp(v / v.norm() * urange(0, maxAngle)).matrix();
}

// MARK: - cameras as the stereo_edges_check records write them (type 0 Pinhole, 1 KannalaBrandt8)

static void putCam(GeometricCamera* c) {
    int type = c->GetType() == GeometricCamera::CAM_PINHOLE ? 0 : 1;
    int np = type == 0 ? 4 : 8;
    putI(type); putI(np);
    for (int k = 0; k < np; k++) putF(c->getParameter(k));
}

static g2o::JacobianWorkspace gWS;
static void linearize(g2o::OptimizableGraph::Edge* e) { e->linearizeOplus(gWS); }
template <typename E> static void putRho(E* e, double delta) {
    g2o::RobustKernelHuber rk; rk.setDelta(delta);
    Eigen::Vector3d rho; rk.robustify(e->chi2(), rho);
    putD(delta); putV3(rho);
}

static const double kDeltaMono = sqrt(5.991), kDeltaStereo = sqrt(7.815);

// MARK: - data

static string W = getenv("ORBSLAM3_UPSTREAM_WORK") ? getenv("ORBSLAM3_UPSTREAM_WORK") : string(getenv("HOME")) + "/.orbslam3-upstream";
static string DS = W + "/datasets";
static string EX = W + "/upstream/ORB_SLAM3/Examples";
static string REF = W + "/reference";

static vector<string> readLines(const string& p) {
    vector<string> v; ifstream f(p); string l;
    while (getline(f, l)) { if (!l.empty() && l.back() == '\r') l.pop_back(); if (!l.empty() && l[0] != '#') v.push_back(l); }
    return v;
}

struct RefPose { double t; Sophus::SE3f Twb; };
static vector<RefPose> readRef(const string& path) {
    vector<RefPose> v;
    for (const string& l : readLines(path)) {
        double t, x, y, z, qx, qy, qz, qw;
        if (sscanf(l.c_str(), "%lf %lf %lf %lf %lf %lf %lf %lf", &t, &x, &y, &z, &qx, &qy, &qz, &qw) != 8) continue;
        Eigen::Quaternionf q((float)qw, (float)qx, (float)qy, (float)qz);
        v.push_back({t, Sophus::SE3f(q.normalized(), Eigen::Vector3f((float)x, (float)y, (float)z))});
    }
    return v;
}
// the reference pose of time stamp t (ns), if one lies within 5 ms
static bool refPose(const vector<RefPose>& ref, double tns, Sophus::SE3f& Twb) {
    auto it = lower_bound(ref.begin(), ref.end(), tns, [](const RefPose& a, double b) { return a.t < b; });
    double best = 5e6; bool ok = false;
    for (auto j = (it == ref.begin() ? it : it - 1); j != ref.end() && j <= it; ++j)
        if (fabs(j->t - tns) < best) { best = fabs(j->t - tns); Twb = j->Twb; ok = true; }
    return ok;
}

// One frame of a window, with its observations of the window's points.
struct Obs { int point; int left; int right; float uR; };   // right: index into mvKeysRight (fisheye), -1 none
struct WFrame { Frame* F; Sophus::SE3f Tcw; vector<Obs> obs; };

// Storage for the stereo frames: the stereo constructor reads mb before it sets it (maxD = mbf / mb in
// ComputeStereoMatches); as in scripts/stereo_check, the Frame is built where mb already holds bf / fx.
alignas(Frame) static unsigned char gFrameStorage[5][sizeof(Frame)];

struct Seq {
    string name; bool fisheye;
    Settings* s; GeometricCamera* c1; GeometricCamera* c2; GeometricCamera* cR;  // cR: EuRoC rectified right camera
    cv::Mat K, D; float bf, thDepth; IMU::Calib calib; float ng, na, ngw, naw;
    ORBextractor *eL, *eR; vector<string> ts; string base; vector<RefPose> ref;
    Sophus::SE3f TrlRig;   // the Trl the records use (EuRoC: (I, (-b, 0, 0)); TUM-VI: Frame::mTrl as stored)
};

static Seq loadSeq(const string& name, bool fisheye) {
    Seq q; q.name = name; q.fisheye = fisheye;
    Frame::mbInitialComputations = true;
    q.s = new Settings(EX + (fisheye ? "/Stereo-Inertial/TUM-VI.yaml" : "/Stereo-Inertial/EuRoC.yaml"), System::IMU_STEREO);
    q.c1 = q.s->camera1(); q.c2 = fisheye ? q.s->camera2() : nullptr;
    q.D = q.s->needToUndistort() ? q.s->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    q.K = cv::Mat::eye(3, 3, CV_32F);
    q.K.at<float>(0, 0) = q.c1->getParameter(0); q.K.at<float>(1, 1) = q.c1->getParameter(1);
    q.K.at<float>(0, 2) = q.c1->getParameter(2); q.K.at<float>(1, 2) = q.c1->getParameter(3);
    q.bf = q.s->bf(); q.thDepth = q.s->b() * q.s->thDepth();
    const float sf = sqrt(q.s->imuFrequency());
    q.ng = q.s->noiseGyro() * sf; q.na = q.s->noiseAcc() * sf; q.ngw = q.s->gyroWalk() / sf; q.naw = q.s->accWalk() / sf;
    q.calib = IMU::Calib(q.s->Tbc(), q.ng, q.na, q.ngw, q.naw);
    q.eL = new ORBextractor(q.s->nFeatures(), q.s->scaleFactor(), q.s->nLevels(), q.s->initThFAST(), q.s->minThFAST());
    q.eR = new ORBextractor(q.s->nFeatures(), q.s->scaleFactor(), q.s->nLevels(), q.s->initThFAST(), q.s->minThFAST());
    if (fisheye) {
        q.ts = readLines(EX + "/Stereo-Inertial/TUM_TimeStamps/dataset-room1_512.txt");
        q.base = DS + "/tum-vi/dataset-room1_512_16/mav0/";
        q.ref = readRef(REF + "/stereo_inertial_tum_vi/room1_512/run1/f_stereo_inertial_tum_vi_room1_512.txt");
        q.cR = nullptr;
    } else {
        string seq = name;
        string tsName = seq == "MH_01_easy" ? "MH01" : "V101";
        q.ts = readLines(EX + "/Stereo-Inertial/EuRoC_TimeStamps/" + tsName + ".txt");
        q.base = DS + "/euroc/" + seq + "/mav0/";
        q.ref = readRef(REF + "/stereo_inertial_euroc/" + seq + "/run1/f_stereo_inertial_euroc_" + seq + ".txt");
        vector<float> p = {q.c1->getParameter(0), q.c1->getParameter(1), q.c1->getParameter(2), q.c1->getParameter(3)};
        q.cR = new Pinhole(p);
        q.TrlRig = Sophus::SE3f(Eigen::Quaternionf(1, 0, 0, 0), Eigen::Vector3f(-q.s->b(), 0, 0));
    }
    if (q.ts.empty() || q.ref.empty()) { fprintf(stderr, "%s: missing time stamps or reference run\n", name.c_str()); exit(1); }
    return q;
}

static Frame* makeFrame(Seq& q, int idx, int slot) {
    Frame* F = nullptr;
    const double t = stod(q.ts[idx]) * 1e-9;
    if (!q.fisheye) {
        cv::Mat imL = cv::imread(q.base + "cam0/data/" + q.ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        cv::Mat imR = cv::imread(q.base + "cam1/data/" + q.ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        if (imL.empty() || imR.empty()) { fprintf(stderr, "missing image %s\n", q.ts[idx].c_str()); exit(1); }
        cv::Mat rL, rR;
        cv::remap(imL, rL, q.s->M1l(), q.s->M2l(), cv::INTER_LINEAR);
        cv::remap(imR, rR, q.s->M1r(), q.s->M2r(), cv::INTER_LINEAR);
        memset(gFrameStorage[slot], 0, sizeof(Frame));
        // (5 Dec 2026) 0 instead while Frame::mbInitialComputations is true, i.e. for the first Frame of the process: what the
        // C++ reads there in practice (zero-filled memory) and what the port passes (Frame.swift); bf / fx after that.
        const float mbPre = Frame::mbInitialComputations ? 0.f : q.bf / q.K.at<float>(0, 0);
        memcpy(gFrameStorage[slot] + offsetof(Frame, mb), &mbPre, sizeof mbPre);
        F = new (gFrameStorage[slot]) Frame(rL, rR, t, q.eL, q.eR, nullptr, q.K, q.D, q.bf, q.thDepth, q.c1, nullptr, q.calib);
    } else {
        cv::Mat imL = cv::imread(q.base + "cam0/data/" + q.ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        cv::Mat imR = cv::imread(q.base + "cam1/data/" + q.ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        if (imL.empty() || imR.empty()) { fprintf(stderr, "missing image %s\n", q.ts[idx].c_str()); exit(1); }
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
        clahe->apply(imL, imL); clahe->apply(imR, imR);
        Sophus::SE3f Tlr = q.s->Tlr();
        F = new Frame(imL, imR, t, q.eL, q.eR, nullptr, q.K, q.D, q.bf, q.thDepth, q.c1, q.c2, Tlr, nullptr, q.calib);
        q.TrlRig = F->mTrl;
    }
    return F;
}
static void freeFrame(Seq& q, Frame* F) { if (q.fisheye) delete F; else F->~Frame(); }

// MARK: - the window: points of the anchor frame, observations in the other frames

struct Window { vector<WFrame> fr; vector<Eigen::Vector3f> X; };

static bool buildWindow(Seq& q, int anchorIdx, Window& W, int maxPoints) {
    const int offs[5] = {0, 3, 6, 9, 12};
    for (int k = 0; k < 5; k++) {
        int idx = anchorIdx + offs[k];
        if (idx >= (int)q.ts.size()) return false;
        Sophus::SE3f Twb;
        if (!refPose(q.ref, stod(q.ts[idx]), Twb)) return false;
        WFrame wf; wf.F = makeFrame(q, idx, k);
        wf.Tcw = (Twb * q.calib.mTbc).inverse();
        wf.F->SetPose(wf.Tcw);
        W.fr.push_back(wf);
    }
    // points: anchor keypoints with a stereo depth, spread over the frame (every n-th)
    Frame* F0 = W.fr[0].F;
    const int nl = q.fisheye ? F0->Nleft : F0->N;
    vector<int> cand;
    for (int i = 0; i < nl; i++) {
        if (q.fisheye ? F0->mvLeftToRightMatch[i] >= 0 : F0->mvDepth[i] > 0) cand.push_back(i);
    }
    int step = max(1, (int)cand.size() / maxPoints);
    for (size_t c = 0; c < cand.size() && (int)W.X.size() < maxPoints; c += step) {
        int i = cand[c];
        Eigen::Vector3f Xw;
        if (q.fisheye) Xw = F0->UnprojectStereoFishEye(i);
        else if (!F0->UnprojectStereo(i, Xw)) continue;
        int j = (int)W.X.size();
        W.X.push_back(Xw);
        W.fr[0].obs.push_back({j, i, q.fisheye ? F0->mvLeftToRightMatch[i] : -1, q.fisheye ? -1.f : F0->mvuRight[i]});
    }
    // associations in frames 1..4: nearest descriptor among the keypoints near the projection
    for (int k = 1; k < 5; k++) {
        Frame* F = W.fr[k].F;
        const Eigen::Matrix3f R = W.fr[k].Tcw.rotationMatrix(); const Eigen::Vector3f t = W.fr[k].Tcw.translation();
        for (const Obs& o0 : W.fr[0].obs) {
            Eigen::Vector3f Xc = R * W.X[o0.point] + t;
            if (Xc(2) < 0.1f) continue;
            Eigen::Vector2f uv = q.c1->project(Xc);
            if (uv(0) < F->mnMinX || uv(0) >= F->mnMaxX || uv(1) < F->mnMinY || uv(1) >= F->mnMaxY) continue;
            const int oct = F0->mvKeysUn[o0.left].octave;
            vector<size_t> near = F->GetFeaturesInArea(uv(0), uv(1), 12.f * F->mvScaleFactors[oct], max(0, oct - 1), oct + 1);
            int best = 51, bestIdx = -1;
            for (size_t n : near) {
                if (q.fisheye && (int)n >= F->Nleft) continue;
                int d = ORBmatcher::DescriptorDistance(F0->mDescriptors.row(o0.left), F->mDescriptors.row((int)n));
                if (d < best) { best = d; bestIdx = (int)n; }
            }
            if (bestIdx < 0) continue;
            W.fr[k].obs.push_back({o0.point, bestIdx, q.fisheye ? F->mvLeftToRightMatch[bestIdx] : -1,
                                   q.fisheye ? -1.f : F->mvuRight[bestIdx]});
        }
    }
    return true;
}

// MARK: - edge records (layout of scripts/stereo_edges_check/oracle.cpp)

static VertexPose* emitCam2(Seq& q, WFrame& wf) {
    Frame* F = wf.F;
    // camera 1: TUM-VI the frame's own; EuRoC the rectified right camera. Trl from the stored
    // quaternion through Sophus::SE3f(Quaternionf(w,x,y,z), t), as the Swift side rebuilds it.
    const Eigen::Quaternionf qs = q.TrlRig.unit_quaternion();
    const Eigen::Vector3f ts = q.TrlRig.translation();
    GeometricCamera* cam1 = q.fisheye ? q.c2 : q.cR;
    F->mpCamera2 = cam1;
    F->mTrl = Sophus::SE3f(Eigen::Quaternionf(qs.w(), qs.x(), qs.y(), qs.z()), ts);
    VertexPose* VP = new VertexPose(F);
    tag("CAM2"); putCam(F->mpCamera); putCam(cam1);
    putF(qs.w()); putF(qs.x()); putF(qs.y()); putF(qs.z()); for (int i = 0; i < 3; i++) putF(ts(i));
    auto putPoseAll = [](const ImuCamPose& p) {
        putM3(p.Rwb); putV3(p.twb);
        putI((long long)p.Rcw.size());
        for (size_t i = 0; i < p.Rcw.size(); i++) { putM3(p.Rcw[i]); putV3(p.tcw[i]); putM3(p.Rcb[i]); putV3(p.tcb[i]); putM3(p.Rbc[i]); putV3(p.tbc[i]); }
        putD(p.bf);
    };
    putPoseAll(VP->estimate());
    putI(1);   // one update of the size of a Levenberg step near convergence
    double upd[6]; for (int j = 0; j < 6; j++) { upd[j] = urange(-1e-3, 1e-3); putD(upd[j]); }
    VP->oplus(upd);
    putPoseAll(VP->estimate());
    endl_();
    if (!q.fisheye) { F->mpCamera2 = nullptr; F->mTrl = Sophus::SE3f(); }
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
// pose as the raw double quaternion (w, x, y, z) + translation of the frame's Tcw
static void putPoseQ(const Sophus::SE3f& Tcw, Eigen::Vector4d& q, Eigen::Vector3d& t) {
    Eigen::Quaterniond qd = Tcw.unit_quaternion().cast<double>();
    q = Eigen::Vector4d(qd.w(), qd.x(), qd.y(), qd.z()); t = Tcw.translation().cast<double>();
}
static void emitTB(bool onlyPose, GeometricCamera* ck, const Sophus::SE3f& Tcw, const Sophus::SE3f& TrlStored,
                   const Eigen::Vector3d& Xw, const Eigen::Vector2d& obs, const Eigen::Matrix2d& info, double delta) {
    Eigen::Vector4d q; Eigen::Vector3d t; putPoseQ(Tcw, q, t);
    g2o::VertexSE3Expmap* VS = new g2o::VertexSE3Expmap();
    VS->setEstimate(g2o::SE3Quat(Eigen::Quaterniond(q(0), q(1), q(2), q(3)), t));
    const Eigen::Quaternionf qs = TrlStored.unit_quaternion(); const Eigen::Vector3f ts = TrlStored.translation();
    Sophus::SE3f Trl(Eigen::Quaternionf(qs.w(), qs.x(), qs.y(), qs.z()), ts);
    g2o::SE3Quat mTrl(Trl.unit_quaternion().cast<double>(), Trl.translation().cast<double>());   // Optimizer.cc
    tag(onlyPose ? "TBP" : "TB"); putCam(ck); for (int i = 0; i < 4; i++) putD(q(i)); putV3(t);
    putF(qs.w()); putF(qs.x()); putF(qs.y()); putF(qs.z()); for (int i = 0; i < 3; i++) putF(ts(i));
    putV3(Xw); putD(obs(0)); putD(obs(1)); putMX(info);
    if (!onlyPose) {
        g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
        EdgeSE3ProjectXYZToBody* e = new EdgeSE3ProjectXYZToBody();
        e->setVertex(0, VPt); e->setVertex(1, VS); e->setMeasurement(obs); e->setInformation(info);
        e->mTrl = mTrl; e->pCamera = ck;
        e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
        delete e; delete VPt;
    } else {
        EdgeSE3ProjectXYZOnlyPoseToBody* e = new EdgeSE3ProjectXYZOnlyPoseToBody();
        e->setVertex(0, VS); e->setMeasurement(obs); e->setInformation(info);
        e->mTrl = mTrl; e->pCamera = ck; e->Xw = Xw;
        e->computeError(); putD(e->error()(0)); putD(e->error()(1)); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
        delete e;
    }
    endl_();
    delete VS;
}
static void emitSS(bool onlyPose, const Frame* F, const Sophus::SE3f& Tcw, const Eigen::Vector3d& Xw,
                   const Eigen::Vector3d& obs, const Eigen::Matrix3d& info, double delta) {
    Eigen::Vector4d q; Eigen::Vector3d t; putPoseQ(Tcw, q, t);
    g2o::VertexSE3Expmap* VS = new g2o::VertexSE3Expmap();
    VS->setEstimate(g2o::SE3Quat(Eigen::Quaterniond(q(0), q(1), q(2), q(3)), t));
    tag(onlyPose ? "SSP" : "SS"); putF(F->fx); putF(F->fy); putF(F->cx); putF(F->cy); putF(F->mbf);
    for (int i = 0; i < 4; i++) putD(q(i)); putV3(t); putV3(Xw); putV3(obs); putMX(info);
    if (!onlyPose) {
        g2o::VertexSBAPointXYZ* VPt = new g2o::VertexSBAPointXYZ(); VPt->setEstimate(Xw);
        g2o::EdgeStereoSE3ProjectXYZ* e = new g2o::EdgeStereoSE3ProjectXYZ();
        e->setVertex(0, VPt); e->setVertex(1, VS); e->setMeasurement(obs); e->setInformation(info);
        e->fx = F->fx; e->fy = F->fy; e->cx = F->cx; e->cy = F->cy; e->bf = F->mbf;
        e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi())); putMX(Eigen::MatrixXd(e->jacobianOplusXj()));
        delete e; delete VPt;
    } else {
        g2o::EdgeStereoSE3ProjectXYZOnlyPose* e = new g2o::EdgeStereoSE3ProjectXYZOnlyPose();
        e->setVertex(0, VS); e->setMeasurement(obs); e->setInformation(info);
        e->fx = F->fx; e->fy = F->fy; e->cx = F->cx; e->cy = F->cy; e->bf = F->mbf; e->Xw = Xw;
        e->computeError(); putV3(e->error()); putD(e->chi2()); putRho(e, delta);
        putI(e->isDepthPositive() ? 1 : 0);
        linearize(e); putMX(Eigen::MatrixXd(e->jacobianOplusXi()));
        delete e;
    }
    endl_();
    delete VS;
}

struct Counts { long frames = 0, points = 0, obs = 0, recs = 0; vector<double> res; };

static void edgesOfWindow(Seq& q, Window& W, Counts& C) {
    for (WFrame& wf : W.fr) {
        Frame* F = wf.F;
        VertexPose* VP = emitCam2(q, wf); C.recs++;
        for (const Obs& o : wf.obs) {
            const Eigen::Vector3f& Xf = W.X[o.point];
            const Eigen::Vector3d Xw = Xf.cast<double>();
            const cv::KeyPoint& kp = F->mvKeysUn[o.left];
            const double inv = F->mvInvLevelSigma2[kp.octave];
            Eigen::Vector2d obs2(kp.pt.x, kp.pt.y);
            Eigen::Matrix2d I2 = Eigen::Matrix2d::Identity() * inv;
            Eigen::Vector3f Xc = wf.Tcw * Xf;
            Eigen::Vector2f pr = q.c1->project(Xc);
            C.res.push_back((pr - Eigen::Vector2f(kp.pt.x, kp.pt.y)).norm());
            C.obs++;
            emitVMO(VP, 0, Xw, obs2, I2, kDeltaMono);
            emitVMOP(VP, 0, Xf, obs2, I2, kDeltaMono);
            C.recs += 2;
            if (!q.fisheye) {
                if (o.uR >= 0) {
                    Eigen::Vector3d obs3(kp.pt.x, kp.pt.y, o.uR);
                    Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity() * inv;
                    emitVST(VP, 0, Xw, obs3, I3, kDeltaStereo);
                    emitVSTP(VP, 0, Xf, obs3, I3, kDeltaStereo);
                    emitSS(false, F, wf.Tcw, Xw, obs3, I3, kDeltaStereo);
                    emitSS(true, F, wf.Tcw, Xw, obs3, I3, kDeltaStereo);
                    // the right rectified camera as camera 1: (uR, v)
                    emitVMO(VP, 1, Xw, Eigen::Vector2d(o.uR, kp.pt.y), I2, kDeltaMono);
                    C.recs += 5;
                }
            } else if (o.right >= 0) {
                const cv::KeyPoint& kr = F->mvKeysRight[o.right];
                const double invR = F->mvInvLevelSigma2[kr.octave];
                Eigen::Vector2d obsR(kr.pt.x, kr.pt.y);
                Eigen::Matrix2d I2R = Eigen::Matrix2d::Identity() * invR;
                emitVMO(VP, 1, Xw, obsR, I2R, kDeltaMono);
                emitVMOP(VP, 1, Xf, obsR, I2R, kDeltaMono);
                emitTB(false, q.c2, wf.Tcw, F->mTrl, Xw, obsR, I2R, kDeltaMono);
                emitTB(true, q.c2, wf.Tcw, F->mTrl, Xw, obsR, I2R, kDeltaMono);
                C.recs += 4;
            }
        }
        delete VP;
    }
}

// MARK: - CAMF records (main.swift of this folder, mode camf)

static void putPoseFull(const ImuCamPose& p) {
    putM3(p.Rwb); putV3(p.twb);
    putI((long long)p.Rcw.size());
    for (size_t i = 0; i < p.Rcw.size(); i++) { putM3(p.Rcw[i]); putV3(p.tcw[i]); putM3(p.Rcb[i]); putV3(p.tcb[i]); putM3(p.Rbc[i]); putV3(p.tbc[i]); }
    putD(p.bf); putM3(p.Rwb0); putM3(p.DR); putI(p.its);
}

static void camfOfWindow(Seq& q, Window& W, Map* pMap) {
    for (int variant = 0; variant < (q.fisheye ? 1 : 2); variant++) {
        // variant 0: as ORB-SLAM3 runs the sequence (EuRoC one camera, TUM-VI two);
        // variant 1 (EuRoC): with the rectified right camera as camera 1
        const bool two = q.fisheye || variant == 1;
        for (WFrame& wf : W.fr) {
            Frame* F = wf.F;
            if (!q.fisheye) {
                F->mpCamera2 = two ? q.cR : nullptr;
                F->mTrl = two ? q.TrlRig : Sophus::SE3f();
            }
            tag("CAMF"); putI(two ? 2 : 1); putCam(F->mpCamera); if (two) putCam(F->mpCamera2);
            putSE3fStored(F->GetPose());
            putSE3fStored(q.calib.mTbc); putF(q.ng); putF(q.na); putF(q.ngw); putF(q.naw);
            if (two) putSE3fStored(F->mTrl);
            putF(F->mbf);
            ImuCamPose pF(F);
            putPoseFull(pF);
            KeyFrame* KF = new KeyFrame(*F, pMap, nullptr);
            VertexPose* VP = new VertexPose(KF);
            putPoseFull(VP->estimate());
            // Project / ProjectStereo / isDepthPositive on up to 6 real points of this frame
            int np = min<int>(6, (int)wf.obs.size());
            putI(np);
            for (int k = 0; k < np; k++) {
                Eigen::Vector3d Xw = W.X[wf.obs[k * (int)wf.obs.size() / max(1, np)].point].cast<double>();
                if (k == np - 1) Xw = -Xw;   // one point behind / elsewhere
                putV3(Xw);
                for (int c = 0; c < (two ? 2 : 1); c++) {
                    Eigen::Vector2d pr = VP->estimate().Project(Xw, c); putD(pr(0)); putD(pr(1));
                    Eigen::Vector3d ps = VP->estimate().ProjectStereo(Xw, c); putV3(ps);
                    putI(VP->estimate().isDepthPositive(Xw, c) ? 1 : 0);
                }
            }
            for (int u = 0; u < 3; u++) {
                double upd[6]; double s = u == 0 ? 1e-6 : (u == 1 ? 1e-3 : 0.05);
                for (int j = 0; j < 6; j++) { upd[j] = urange(-s, s); putD(upd[j]); }
                VP->oplus(upd);
                putPoseFull(VP->estimate());
            }
            endl_();
            delete VP; delete KF;
        }
        if (!q.fisheye) for (WFrame& wf : W.fr) { wf.F->mpCamera2 = nullptr; wf.F->mTrl = Sophus::SE3f(); }
    }
}

// MARK: - BA problems (layout of stereo_edges_check: BA6, PO, BAI, POI)

static g2o::SE3Quat perturbQ(const Sophus::SE3f& Tcw, bool exact, Eigen::Vector4d& qraw, Eigen::Vector3d& traw) {
    Eigen::Matrix3d R = Tcw.rotationMatrix().cast<double>();
    Eigen::Vector3d t = Tcw.translation().cast<double>();
    if (!exact) { R = rrot(0.3 * M_PI / 180) * R; t += rv3(0.01); }
    Eigen::Quaterniond qq(R);
    qraw = Eigen::Vector4d(qq.w(), qq.x(), qq.y(), qq.z()); traw = t;
    return g2o::SE3Quat(Eigen::Quaterniond(qraw(0), qraw(1), qraw(2), qraw(3)), traw);
}
static void putResults(g2o::SparseOptimizer& opt, double chiBefore, int its, const vector<g2o::OptimizableGraph::Edge*>& edges) {
    opt.computeActiveErrors();
    putD(chiBefore); putI(its); putD(opt.activeRobustChi2());
    putI((long long)edges.size());
    for (auto* e : edges) putD(e->chi2());
}

// one edge of a problem: type 0 stereo, 1 mono camera 0, 2 camera 1 (ToBody / EdgeMono(1))
struct PE { int type, point, frame; Eigen::Vector3d obs; double inf, del; };

static vector<PE> problemEdges(Seq& q, Window& W, int onlyFrame, bool inertial) {
    vector<PE> v;
    for (int k = 0; k < (int)W.fr.size(); k++) {
        if (onlyFrame >= 0 && k != onlyFrame) continue;
        Frame* F = W.fr[k].F;
        for (const Obs& o : W.fr[k].obs) {
            const cv::KeyPoint& kp = F->mvKeysUn[o.left];
            const double inv = F->mvInvLevelSigma2[kp.octave];
            if (!q.fisheye) {
                if (o.uR >= 0) {
                    // inertial problems: every third stereo observation as a camera-1 observation (uR, v)
                    if (inertial && o.point % 3 == 2)
                        v.push_back({2, o.point, k, Eigen::Vector3d(o.uR, kp.pt.y, 0), inv, kDeltaMono});
                    else
                        v.push_back({0, o.point, k, Eigen::Vector3d(kp.pt.x, kp.pt.y, o.uR), inv, kDeltaStereo});
                } else {
                    v.push_back({1, o.point, k, Eigen::Vector3d(kp.pt.x, kp.pt.y, 0), inv, kDeltaMono});
                }
            } else {
                v.push_back({1, o.point, k, Eigen::Vector3d(kp.pt.x, kp.pt.y, 0), inv, kDeltaMono});
                if (o.right >= 0) {
                    const cv::KeyPoint& kr = F->mvKeysRight[o.right];
                    v.push_back({2, o.point, k, Eigen::Vector3d(kr.pt.x, kr.pt.y, 0), F->mvInvLevelSigma2[kr.octave], kDeltaMono});
                }
            }
        }
    }
    return v;
}

static void problemSE3(Seq& q, Window& W, bool onlyPose) {
    Frame* F0 = W.fr[0].F;
    const int pf = (int)W.fr.size() - 1;   // the pose-only problem uses the last frame
    const int nP = onlyPose ? 1 : (int)W.fr.size();
    const int nX = onlyPose ? 0 : (int)W.X.size();
    GeometricCamera* cl = q.c1; GeometricCamera* cr = q.fisheye ? q.c2 : q.cR;
    const float mbf = F0->mbf;
    const Eigen::Quaternionf qs = q.TrlRig.unit_quaternion(); const Eigen::Vector3f ts = q.TrlRig.translation();
    Sophus::SE3f Trl(Eigen::Quaternionf(qs.w(), qs.x(), qs.y(), qs.z()), ts);
    g2o::SE3Quat mTrl(Trl.unit_quaternion().cast<double>(), Trl.translation().cast<double>());

    g2o::SparseOptimizer opt;
    g2o::OptimizationAlgorithmLevenberg* solver;
    if (onlyPose) solver = new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolver_6_3(new g2o::LinearSolverDense<g2o::BlockSolver_6_3::PoseMatrixType>()));
    else solver = new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolver_6_3(new g2o::LinearSolverEigen<g2o::BlockSolver_6_3::PoseMatrixType>()));
    opt.setAlgorithm(solver);
    tag(onlyPose ? "PO" : "BA6"); putCam(cl); putCam(cr); putF(mbf);
    putF(qs.w()); putF(qs.x()); putF(qs.y()); putF(qs.z()); for (int i = 0; i < 3; i++) putF(ts(i));
    putI(nP);
    for (int i = 0; i < nP; i++) {
        const int k = onlyPose ? pf : i;
        Eigen::Vector4d qraw; Eigen::Vector3d traw;
        g2o::SE3Quat T = perturbQ(W.fr[k].Tcw, !onlyPose && i == 0, qraw, traw);
        auto* v = new g2o::VertexSE3Expmap(); v->setEstimate(T); v->setId(i); v->setFixed(!onlyPose && i == 0);
        opt.addVertex(v);
        putI(i); putI(v->fixed() ? 1 : 0); for (int j = 0; j < 4; j++) putD(qraw(j)); putV3(traw);
    }
    const int base = nP;
    if (!onlyPose) {
        putI(nX);
        for (int j = 0; j < nX; j++) {
            Eigen::Vector3d X0 = W.X[j].cast<double>();
            auto* v = new g2o::VertexSBAPointXYZ(); v->setEstimate(X0); v->setId(base + j); v->setMarginalized(true);
            opt.addVertex(v);
            putV3(X0);
        }
    }
    vector<PE> pes = problemEdges(q, W, onlyPose ? pf : -1, false);
    vector<g2o::OptimizableGraph::Edge*> edges;
    putI((long long)pes.size());
    for (const PE& pe : pes) {
        g2o::OptimizableGraph::Edge* e = nullptr;
        const int v1 = onlyPose ? 0 : pe.frame, v0 = base + pe.point;
        const Eigen::Vector3d Xw = W.X[pe.point].cast<double>();
        if (!onlyPose) {
            if (pe.type == 0) {
                auto* s = new g2o::EdgeStereoSE3ProjectXYZ();
                s->setVertex(0, opt.vertex(v0)); s->setVertex(1, opt.vertex(v1)); s->setMeasurement(pe.obs);
                s->setInformation(Eigen::Matrix3d::Identity() * pe.inf);
                s->fx = cl->getParameter(0); s->fy = cl->getParameter(1); s->cx = cl->getParameter(2); s->cy = cl->getParameter(3); s->bf = mbf; e = s;
            } else if (pe.type == 1) {
                auto* s = new ORB_SLAM3::EdgeSE3ProjectXYZ();
                s->setVertex(0, opt.vertex(v0)); s->setVertex(1, opt.vertex(v1)); s->setMeasurement(pe.obs.head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * pe.inf); s->pCamera = cl; e = s;
            } else {
                auto* s = new EdgeSE3ProjectXYZToBody();
                s->setVertex(0, opt.vertex(v0)); s->setVertex(1, opt.vertex(v1)); s->setMeasurement(pe.obs.head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * pe.inf); s->mTrl = mTrl; s->pCamera = cr; e = s;
            }
        } else {
            if (pe.type == 0) {
                auto* s = new g2o::EdgeStereoSE3ProjectXYZOnlyPose();
                s->setVertex(0, opt.vertex(0)); s->setMeasurement(pe.obs);
                s->setInformation(Eigen::Matrix3d::Identity() * pe.inf);
                s->fx = cl->getParameter(0); s->fy = cl->getParameter(1); s->cx = cl->getParameter(2); s->cy = cl->getParameter(3); s->bf = mbf; s->Xw = Xw; e = s;
            } else if (pe.type == 1) {
                auto* s = new ORB_SLAM3::EdgeSE3ProjectXYZOnlyPose();
                s->setVertex(0, opt.vertex(0)); s->setMeasurement(pe.obs.head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * pe.inf); s->pCamera = cl; s->Xw = Xw; e = s;
            } else {
                auto* s = new EdgeSE3ProjectXYZOnlyPoseToBody();
                s->setVertex(0, opt.vertex(0)); s->setMeasurement(pe.obs.head<2>());
                s->setInformation(Eigen::Matrix2d::Identity() * pe.inf); s->mTrl = mTrl; s->pCamera = cr; s->Xw = Xw; e = s;
            }
        }
        auto* rk = new g2o::RobustKernelHuber; e->setRobustKernel(rk); rk->setDelta(pe.del);
        opt.addEdge(e);
        edges.push_back(e);
        putI(pe.type); putI(v0); putI(v1); putV3(pe.obs); putD(pe.inf); putD(pe.del);
        if (onlyPose) putV3(Xw);
    }
    opt.initializeOptimization();
    opt.computeActiveErrors();
    double chiBefore = opt.activeRobustChi2();
    int its = opt.optimize(10);
    putResults(opt, chiBefore, its, edges);
    for (int i = 0; i < nP; i++) {
        g2o::SE3Quat T = static_cast<g2o::VertexSE3Expmap*>(opt.vertex(i))->estimate();
        Eigen::Quaterniond qq = T.rotation(); putD(qq.w()); putD(qq.x()); putD(qq.y()); putD(qq.z()); putV3(T.translation());
    }
    if (!onlyPose) for (int j = 0; j < nX; j++) putV3(static_cast<g2o::VertexSBAPointXYZ*>(opt.vertex(base + j))->estimate());
    endl_();
}

static void problemPose(Seq& q, Window& W, bool onlyPose) {
    Frame* F0 = W.fr[0].F;
    const int pf = (int)W.fr.size() - 1;
    const int nP = onlyPose ? 1 : (int)W.fr.size();
    const int nX = onlyPose ? 0 : (int)W.X.size();
    GeometricCamera* c0 = q.c1; GeometricCamera* c1 = q.fisheye ? q.c2 : q.cR;
    const Eigen::Matrix3d Rbc0 = q.calib.mTbc.rotationMatrix().cast<double>();
    const Eigen::Vector3d tbc0 = q.calib.mTbc.translation().cast<double>();
    const Eigen::Matrix3d Rcb0 = Rbc0.transpose(); const Eigen::Vector3d tcb0 = -Rcb0 * tbc0;
    const Eigen::Matrix3d Rrl = q.TrlRig.rotationMatrix().cast<double>(); const Eigen::Vector3d trl = q.TrlRig.translation().cast<double>();
    const Eigen::Matrix3d Rcb1 = Rrl * Rcb0; const Eigen::Vector3d tcb1 = Rrl * tcb0 + trl;
    const Eigen::Matrix3d Rbc1 = Rcb1.transpose(); const Eigen::Vector3d tbc1 = -Rbc1 * tcb1;
    const double bf = F0->mbf;

    g2o::SparseOptimizer opt;
    if (onlyPose) opt.setAlgorithm(new g2o::OptimizationAlgorithmGaussNewton(new g2o::BlockSolverX(new g2o::LinearSolverDense<g2o::BlockSolverX::PoseMatrixType>())));
    else opt.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolverX(new g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>())));
    tag(onlyPose ? "POI" : "BAI"); putCam(c0); putCam(c1);
    putM3(Rbc0); putV3(tbc0); putM3(Rbc1); putV3(tbc1); putD(bf);
    putI(nP);
    for (int i = 0; i < nP; i++) {
        const int k = onlyPose ? pf : i;
        const Sophus::SE3f Twb = W.fr[k].Tcw.inverse() * q.calib.mTcb;
        Eigen::Matrix3d Rwb = Twb.rotationMatrix().cast<double>(); Eigen::Vector3d twb = Twb.translation().cast<double>();
        if (onlyPose || i != 0) { Rwb = Rwb * rrot(0.3 * M_PI / 180); twb += rv3(0.01); }
        Eigen::Matrix3d Rbw = Rwb.transpose(); Eigen::Vector3d tbw = -Rbw * twb;
        vector<Eigen::Matrix3d> Rcw = {Rcb0 * Rbw, Rcb1 * Rbw}, Rbc = {Rbc0, Rbc1};
        vector<Eigen::Vector3d> tcw = {Rcb0 * tbw + tcb0, Rcb1 * tbw + tcb1}, tbc = {tbc0, tbc1};
        ImuCamPose p; p.SetParam(Rcw, tcw, Rbc, tbc, bf); p.pCamera = {c0, c1};
        auto* v = new VertexPose(); v->setEstimate(p); v->setId(i); v->setFixed(!onlyPose && i == 0);
        opt.addVertex(v);
        putI(i); putI(v->fixed() ? 1 : 0);
        for (int c = 0; c < 2; c++) { putM3(Rcw[c]); putV3(tcw[c]); }
    }
    const int base = nP;
    if (!onlyPose) {
        putI(nX);
        for (int j = 0; j < nX; j++) {
            Eigen::Vector3d X0 = W.X[j].cast<double>();
            auto* v = new g2o::VertexSBAPointXYZ(); v->setEstimate(X0); v->setId(base + j); v->setMarginalized(true);
            opt.addVertex(v);
            putV3(X0);
        }
    }
    vector<PE> pes = problemEdges(q, W, onlyPose ? pf : -1, true);
    vector<g2o::OptimizableGraph::Edge*> edges;
    putI((long long)pes.size());
    for (const PE& pe : pes) {
        g2o::OptimizableGraph::Edge* e = nullptr;
        const int v1 = onlyPose ? 0 : pe.frame, v0 = base + pe.point;
        const Eigen::Vector3f xw = W.X[pe.point];
        if (!onlyPose) {
            if (pe.type == 0) {
                auto* s = new EdgeStereo(0); s->setVertex(0, opt.vertex(v0)); s->setVertex(1, opt.vertex(v1));
                s->setMeasurement(pe.obs); s->setInformation(Eigen::Matrix3d::Identity() * pe.inf); e = s;
            } else {
                auto* s = new EdgeMono(pe.type - 1); s->setVertex(0, opt.vertex(v0)); s->setVertex(1, opt.vertex(v1));
                s->setMeasurement(pe.obs.head<2>()); s->setInformation(Eigen::Matrix2d::Identity() * pe.inf); e = s;
            }
        } else {
            if (pe.type == 0) {
                auto* s = new EdgeStereoOnlyPose(xw); s->setVertex(0, opt.vertex(0));
                s->setMeasurement(pe.obs); s->setInformation(Eigen::Matrix3d::Identity() * pe.inf); e = s;
            } else {
                auto* s = new EdgeMonoOnlyPose(xw, pe.type - 1); s->setVertex(0, opt.vertex(0));
                s->setMeasurement(pe.obs.head<2>()); s->setInformation(Eigen::Matrix2d::Identity() * pe.inf); e = s;
            }
        }
        auto* rk = new g2o::RobustKernelHuber; e->setRobustKernel(rk); rk->setDelta(pe.del);
        opt.addEdge(e);
        edges.push_back(e);
        putI(pe.type); putI(v0); putI(v1); putV3(pe.obs); putD(pe.inf); putD(pe.del);
        if (onlyPose) for (int i = 0; i < 3; i++) putF(xw(i));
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

// MARK: - main

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: oracle_ext <outdir> [windows per sequence]\n"); return 2; }
    const string out = argv[1];
    const int nWin = argc >= 3 ? atoi(argv[2]) : 3;
    FILE* fE = fopen((out + "/real_edges.txt").c_str(), "w");
    FILE* fB = fopen((out + "/real_ba.txt").c_str(), "w");
    FILE* fC = fopen((out + "/real_camf.txt").c_str(), "w");
    if (!fE || !fB || !fC) { perror(out.c_str()); return 2; }
    Map* pMap = new Map();
    gWS.updateSize(4, 6 * 6);   // as stereo_edges_check: room for every edge's Jacobians
    gWS.allocate();
    const char* names[3] = {"MH_01_easy", "V1_01_easy", "room1_512"};
    for (int sIdx = 0; sIdx < 3; sIdx++) {
        Seq q = loadSeq(names[sIdx], sIdx == 2);
        Counts C;
        int nDone = 0;
        // anchors spread over the part of the sequence the reference run tracked
        for (int w = 0; w < 4 * nWin && nDone < nWin; w++) {
            int anchor = (int)((0.15 + 0.7 * (w % nWin) / max(1, nWin - 1) + 0.013 * (w / nWin)) * (q.ts.size() - 20));
            Window W;
            if (!buildWindow(q, anchor, W, 120)) { for (WFrame& wf : W.fr) freeFrame(q, wf.F); continue; }
            nDone++;
            C.frames += (long)W.fr.size(); C.points += (long)W.X.size();
            gOut = fE; edgesOfWindow(q, W, C);
            gOut = fC; camfOfWindow(q, W, pMap);
            gOut = fB; problemSE3(q, W, false); problemSE3(q, W, true); problemPose(q, W, false); problemPose(q, W, true);
            for (WFrame& wf : W.fr) freeFrame(q, wf.F);
        }
        sort(C.res.begin(), C.res.end());
        double med = C.res.empty() ? 0 : C.res[C.res.size() / 2], p90 = C.res.empty() ? 0 : C.res[C.res.size() * 9 / 10];
        printf("%-11s %s: %d windows, %ld frames, %ld points, %ld observations, %ld edge records; "
               "reprojection of the reference poses: median %.2f px, 90%% %.2f px\n",
               names[sIdx], q.fisheye ? "KB8 two cameras" : "Pinhole rectified", nDone, C.frames, C.points, C.obs, C.recs, med, p90);
        if (nDone == 0) { fprintf(stderr, "%s: no window\n", names[sIdx]); return 1; }
    }
    fclose(fE); fclose(fB); fclose(fC);
    return 0;
}
