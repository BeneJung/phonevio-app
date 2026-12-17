//
//  oracle.cpp (scripts/kb8_check)
//  phonevio: verification of the Swift port of ORB-SLAM3's fisheye camera (KannalaBrandt8.swift).
//
//  The C++ side of the check. It calls the ORIGINAL ORB_SLAM3::KannalaBrandt8 of the C++ ORB-SLAM3 static
//  library (~/.orbslam3-upstream/build/macos/liborbslam3.a) and OpenCV 4.10, and writes inputs and results
//  to a text file. main.swift (the Swift side) reads the file, recomputes every result with the port
//  and compares bit for bit.
//
//    oracle <out.txt> [scale]     scale multiplies the number of random cases (default 1)
//
//  Cameras: 0 and 1 are the TUM-VI room 512 px stereo pair (Examples/Stereo-Inertial/TUM-VI.yaml,
//  values rounded to float as Settings reads them), 2-5 random parameters, 6 = camera 0 with
//  precision 1e-4 (second constructor), 7 = copy of camera 0 (copy constructor).
//  Records (one per line, floats / doubles as bit patterns %08x / %016llx):
//    CAM     id kind src p0..p7 precision
//    TOK     id K(9, row-major) uncertainty2
//    ISEQ    i j result              (and ISEQP i: against a Pinhole)
//    PROJ    cam x y z | project(cv::Point3f) project(Vector3f) projectMat
//    PROJD   cam x y z | project(Vector3d) projectJac(6, row-major)
//    UNPROJ  cam u v | unproject unprojectEig
//    FUND    cam u v | fisheye::undistortPoints as ReconstructWithTwoViews calls it, CV_32FC2 (2 floats)
//                      (the CV_64FC2 doubles are gone: the plain port has no double overload)
//    TRIM    c1 c2 kp1 kp2 R12(9) t12(3) sigmaLevel unc | TriangulateMatches p3D epipolarConstrain
//            flipSigma flipUnc (see emitTrim)
//    ROWDOT  M(9) v(3) | M.row(2).dot(v)
//    MAT     c1 c2 kp1 kp2 q1(xyzw) t1 q2 t2 sigma1 sigma2 | matchAndtriangulate x3D flip1 flip2 (see emitMat)
//    TWOV    cam n1 n2 kp1.. kp2.. matches.. | ok T21(3x4, row-major) nP3D P3D.. triangulated(0/1 string)
//    TRIMNF  as TRIM up to unc | C++ TriangulateMatches (not compared: the 4x4 system is not finite and
//            Eigen leaves V uninitialised; main.swift checks that the port returns NaN, which is rejected)
//    MATNF   as MAT up to sigma2 | C++ matchAndtriangulate (not compared, same reason; counted)
//  Edge section (after TWOV): cameras 8-14 (CAM kind 3 = default constructor) and special inputs, see
//  "adversarial edge cases" below.
//  p3D / x3D are preset to -7777 so an untouched output is compared too.
//  Random inputs: xorshift64* with a fixed seed; the 3D points and the keypoints are made with this
//  library's project(). DUtils::Random (RANSAC of TwoViewReconstruction) is seeded once with 0 by the
//  first Reconstruct, in both programs; the scenes run in the same order.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/calib3d.hpp>
#include <sophus/se3.hpp>
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"

using namespace std;
using ORB_SLAM3::KannalaBrandt8;

static FILE* gOut = nullptr;
static void putF(float v) { uint32_t u; memcpy(&u, &v, 4); fprintf(gOut, " %08x", u); }
static void putD(double v) { uint64_t u; memcpy(&u, &v, 8); fprintf(gOut, " %016llx", (unsigned long long)u); }
static void putI(long long v) { fprintf(gOut, " %lld", v); }
static void tag(const char* t) { fprintf(gOut, "%s", t); }
static void endl_() { fprintf(gOut, "\n"); }

static uint64_t gRng = 0x2545F4914F6CDD1DULL;
static double urand() {  // xorshift64*, [0, 1)
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double urange(double a, double b) { return a + (b - a) * urand(); }
static double gauss() {  // Box-Muller
    double u1 = urand(), u2 = urand();
    if (u1 < 1e-300) u1 = 1e-300;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

static cv::KeyPoint kp(float x, float y) { return cv::KeyPoint(x, y, 1.f, -1.f, 0.f, 0, -1); }

static Eigen::Matrix3f randRot(double maxAngle) {
    Eigen::Vector3d axis(gauss(), gauss(), gauss());
    axis.normalize();
    return Eigen::AngleAxisd(urange(-maxAngle, maxAngle), axis).toRotationMatrix().cast<float>();
}
static Eigen::Quaternionf randQuat() {
    // raw (not normalised) quaternion: SE3f(q, t) normalises it, in C++ and in the port
    Eigen::Quaterniond q(gauss(), gauss(), gauss(), gauss());
    double n = q.norm();
    return Eigen::Quaternionf((float)(q.w() / n * urange(0.9, 1.1)), (float)(q.x() / n), (float)(q.y() / n),
                              (float)(q.z() / n));
}
// Smallest positive float x (as bits) with pass(x) true, by bisection over the bit patterns (pass is
// monotone in x); 0xffffffff if pass(1e30) is false. Used to read thresholded internal values (the
// squared reprojection errors) out of functions that only return a code.
template <class F> static uint32_t flipBits(F pass) {
    uint32_t lo = 0, hi = 0x7149f2ca;  // 1e30f
    float fh; memcpy(&fh, &hi, 4);
    if (!pass(fh)) return 0xffffffffu;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        float fm; memcpy(&fm, &mid, 4);
        if (pass(fm)) hi = mid; else lo = mid + 1;
    }
    return lo;
}
static void putU(uint32_t u) { fprintf(gOut, " %08x", u); }
static const float kBig = 1e30f;
static const uint32_t kNA = 0xfffffffeu;

// TRIM record. Probes: the smallest sigmaLevel (unc = 1e30) for which TriangulateMatches does not
// return -4, and the smallest unc (sigmaLevel = 1e30) for which it does not return -5; kNA where the
// check is not reached.
static void emitTrim(const vector<KannalaBrandt8*>& cams, int i1, int i2, float x1, float y1, float x2, float y2,
                     const Eigen::Matrix3f& R12, const Eigen::Vector3f& t12, float sigmaLevel, float unc) {
    KannalaBrandt8* c1 = cams[i1];
    KannalaBrandt8* c2 = cams[i2];
    cv::KeyPoint k1 = kp(x1, y1), k2 = kp(x2, y2);
    Eigen::Vector3f p3D(-7777.f, -7777.f, -7777.f);
    float ret = c1->TriangulateMatches(c2, k1, k2, R12, t12, sigmaLevel, unc, p3D);
    bool ec = c1->epipolarConstrain(c2, k1, k2, R12, t12, sigmaLevel, unc);
    Eigen::Vector3f tmp;
    float rb = c1->TriangulateMatches(c2, k1, k2, R12, t12, kBig, kBig, tmp);
    uint32_t fs = kNA, fu = kNA;
    if (rb != -1.f && rb != -2.f && rb != -3.f)
        fs = flipBits([&](float s) { Eigen::Vector3f t; return c1->TriangulateMatches(c2, k1, k2, R12, t12, s, kBig, t) != -4.f; });
    if (rb > 0)
        fu = flipBits([&](float u) { Eigen::Vector3f t; return c1->TriangulateMatches(c2, k1, k2, R12, t12, kBig, u, t) != -5.f; });
    tag("TRIM"); putI(i1); putI(i2); putF(x1); putF(y1); putF(x2); putF(y2);
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(R12(r, c));
    putF(t12(0)); putF(t12(1)); putF(t12(2)); putF(sigmaLevel); putF(unc);
    putF(ret); putF(p3D(0)); putF(p3D(1)); putF(p3D(2)); putI(ec); putU(fs); putU(fu); endl_();
}

// MAT record. Probes: where matchAndtriangulate(sigma1 = 1e30, sigma2 = 1e30) is true, the smallest
// sigmaLevel1 (sigmaLevel2 = 1e30) and the smallest sigmaLevel2 (sigmaLevel1 = 1e30) for which it is true.
static void emitMat(const vector<KannalaBrandt8*>& cams, int i1, int i2, float x1, float y1, float x2, float y2,
                    const Eigen::Quaternionf& q1, const Eigen::Vector3f& t1, const Eigen::Quaternionf& q2,
                    const Eigen::Vector3f& t2, float s1, float s2) {
    KannalaBrandt8* c1 = cams[i1];
    KannalaBrandt8* c2 = cams[i2];
    Sophus::SE3f Tcw1(q1, t1), Tcw2(q2, t2);
    cv::KeyPoint k1 = kp(x1, y1), k2 = kp(x2, y2);
    Eigen::Vector3f x3D(-7777.f, -7777.f, -7777.f);
    bool ok = c1->matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, s1, s2, x3D);
    Eigen::Vector3f tmp;
    uint32_t f1 = kNA, f2 = kNA;
    if (c1->matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, kBig, kBig, tmp)) {
        f1 = flipBits([&](float s) { Eigen::Vector3f t; return c1->matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, s, kBig, t); });
        f2 = flipBits([&](float s) { Eigen::Vector3f t; return c1->matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, kBig, s, t); });
    }
    tag("MAT"); putI(i1); putI(i2); putF(x1); putF(y1); putF(x2); putF(y2);
    putF(q1.x()); putF(q1.y()); putF(q1.z()); putF(q1.w()); putF(t1(0)); putF(t1(1)); putF(t1(2));
    putF(q2.x()); putF(q2.y()); putF(q2.z()); putF(q2.w()); putF(t2(0)); putF(t2(1)); putF(t2(2));
    putF(s1); putF(s2);
    putI(ok); putF(x3D(0)); putF(x3D(1)); putF(x3D(2)); putU(f1); putU(f2); endl_();
}

// a unit vector at angle alpha from the unit vector r, in a random direction
static Eigen::Vector3d rotateAway(const Eigen::Vector3d& r, double alpha) {
    Eigen::Vector3d a = r.cross(Eigen::Vector3d(gauss(), gauss(), gauss())).normalized();
    return Eigen::AngleAxisd(alpha, a) * r;
}

// a point in a camera frame at angle theta off the optical axis, azimuth psi, distance rho
static Eigen::Vector3d dirPoint(double theta, double psi, double rho) {
    return Eigen::Vector3d(rho * sin(theta) * cos(psi), rho * sin(theta) * sin(psi), rho * cos(theta));
}

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: oracle <out.txt> [scale]\n"); return 2; }
    gOut = fopen(argv[1], "w");
    if (!gOut) { perror("fopen"); return 1; }
    const double scale = argc > 2 ? atof(argv[2]) : 1.0;
    auto N = [&](int n) { return (int)(n * scale); };

    // MARK: cameras
    vector<vector<float>> params;
    params.push_back({(float)190.97847715128717, (float)190.9733070521226, (float)254.93170605935475,
                      (float)256.8974428996504, (float)0.0034823894022493434, (float)0.0007150348452162257,
                      (float)-0.0020532361418706202, (float)0.00020293673591811182});
    params.push_back({(float)190.44236969414825, (float)190.4344384721956, (float)252.59949716835982,
                      (float)254.91723064636983, (float)0.0034003170790442797, (float)0.001766278153469831,
                      (float)-0.00266312569781606, (float)0.0003299517423931039});
    for (int i = 0; i < 4; i++) {
        float f = (float)urange(150, 600);
        float W = (float)urange(400, 1400);
        params.push_back({f * (float)urange(0.99, 1.01), f * (float)urange(0.99, 1.01), W / 2 + (float)urange(-20, 20),
                          W / 2 * (float)urange(0.7, 1.0) + (float)urange(-20, 20), (float)urange(-0.08, 0.08),
                          (float)urange(-0.03, 0.03), (float)urange(-0.01, 0.01), (float)urange(-0.003, 0.003)});
    }
    vector<KannalaBrandt8*> cams;
    vector<float> camW;  // image width for the pixel samples
    for (int i = 0; i < 6; i++) {
        cams.push_back(new KannalaBrandt8(params[i]));
        camW.push_back(i < 2 ? 512.f : 2 * params[i][2]);
        tag("CAM"); putI(i); putI(0); putI(-1);
        for (float p : params[i]) putF(p);
        putF(cams[i]->GetPrecision()); endl_();
    }
    cams.push_back(new KannalaBrandt8(params[0], 1e-4f));
    camW.push_back(512.f);
    tag("CAM"); putI(6); putI(1); putI(-1); for (float p : params[0]) putF(p); putF(1e-4f); endl_();
    cams.push_back(new KannalaBrandt8(cams[0]));
    camW.push_back(512.f);
    tag("CAM"); putI(7); putI(2); putI(0); for (float p : params[0]) putF(p); putF(cams[7]->GetPrecision()); endl_();
    const int nCams = (int)cams.size();
    params.push_back(params[0]);  // cameras 6 and 7 have camera 0's parameters
    params.push_back(params[0]);

    // MARK: toK_, uncertainty2, IsEqual
    for (int i = 0; i < nCams; i++) {
        Eigen::Matrix3f K = cams[i]->toK_();
        tag("TOK"); putI(i);
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(K(r, c));
        putF(cams[i]->uncertainty2(Eigen::Vector2d(urange(0, 500), urange(0, 500)))); endl_();
    }
    ORB_SLAM3::Pinhole pin(vector<float>{params[0][0], params[0][1], params[0][2], params[0][3]});
    for (int i = 0; i < nCams; i++) {
        for (int j = 0; j < nCams; j++) { tag("ISEQ"); putI(i); putI(j); putI(cams[i]->IsEqual(cams[j])); endl_(); }
        tag("ISEQP"); putI(i); putI(cams[i]->IsEqual(&pin)); endl_();
    }

    // MARK: project (float and double), projectJac
    for (int ci = 0; ci < nCams; ci++) {
        KannalaBrandt8* cam = cams[ci];
        const int n = N(ci < 6 ? 6000 : 1000);
        for (int k = 0; k < n + 12; k++) {
            Eigen::Vector3d P;
            if (k < 12) {
                // special points: on the axis, at exactly 90 deg, behind, at the origin, tiny
                const double sp[12][3] = {{0, 0, 1}, {0, 0, 5}, {1, 0, 0}, {0, -2, 0}, {0.3, 0.4, 0}, {0, 0, -1},
                                          {0.1, 0.2, -1}, {0, 0, 0}, {1e-20, 0, 1}, {1e-6, -1e-6, 1e-3},
                                          {-3, 4, 1e-7}, {2, 2, -1e-7}};
                P = Eigen::Vector3d(sp[k][0], sp[k][1], sp[k][2]);
            } else {
                double u = urand();
                double theta = u < 0.15 ? urange(1.45, 1.70) : u < 0.2 ? urange(0, 0.02) : urange(0, 1.75);
                P = dirPoint(theta, urange(-M_PI, M_PI), exp(urange(log(0.05), log(100.0))));
            }
            cv::Point3f p3((float)P.x(), (float)P.y(), (float)P.z());
            Eigen::Vector3f pf(p3.x, p3.y, p3.z);
            tag("PROJ"); putI(ci); putF(p3.x); putF(p3.y); putF(p3.z);
            cv::Point2f a = cam->project(p3);
            Eigen::Vector2f b = cam->project(pf);
            Eigen::Vector2f c = cam->projectMat(p3);
            putF(a.x); putF(a.y); putF(b(0)); putF(b(1)); putF(c(0)); putF(c(1)); endl_();

            Eigen::Vector3d pd = P;
            if (k >= 12) pd += Eigen::Vector3d(gauss(), gauss(), gauss()) * 1e-3 * P.norm();
            tag("PROJD"); putI(ci); putD(pd.x()); putD(pd.y()); putD(pd.z());
            Eigen::Vector2d e = cam->project(pd);
            Eigen::Matrix<double, 2, 3> J = cam->projectJac(pd);
            putD(e(0)); putD(e(1));
            for (int r = 0; r < 2; r++) for (int cc = 0; cc < 3; cc++) putD(J(r, cc));
            endl_();
        }
    }

    // MARK: unproject, unprojectEig, fisheye::undistortPoints
    for (int ci = 0; ci < nCams; ci++) {
        KannalaBrandt8* cam = cams[ci];
        const float W = camW[ci];
        const float H = ci < 2 || ci >= 6 ? 512.f : 2 * params[ci][3];
        const int n = N(ci < 6 ? 6000 : 1000);
        vector<cv::Point2f> pts;
        pts.push_back(cv::Point2f(params[ci][2], params[ci][3]));  // the principal point: theta_d = 0
        pts.push_back(cv::Point2f(params[ci][2] + 1e-5f, params[ci][3]));
        pts.push_back(cv::Point2f(0, 0));
        pts.push_back(cv::Point2f(W, H));
        pts.push_back(cv::Point2f(-5 * W, 0.5f * H));  // far outside: theta_d clamped to pi/2
        for (int k = 0; k < n; k++) {
            double u = urand();
            if (u < 0.5) {
                pts.push_back(cv::Point2f((float)urange(-0.15 * W, 1.15 * W), (float)urange(-0.15 * H, 1.15 * H)));
            } else {
                // a projected point (inside the valid fisheye disc), up to 100 deg off the axis
                Eigen::Vector3d P = dirPoint(urange(0, 1.75), urange(-M_PI, M_PI), 1.0);
                Eigen::Vector2f q = cam->project(Eigen::Vector3f(P.cast<float>()));
                pts.push_back(cv::Point2f(q(0), q(1)));
            }
        }
        for (const cv::Point2f& p : pts) {
            cv::Point3f r = cam->unproject(p);
            Eigen::Vector3f re = cam->unprojectEig(p);
            tag("UNPROJ"); putI(ci); putF(p.x); putF(p.y);
            putF(r.x); putF(r.y); putF(r.z); putF(re(0)); putF(re(1)); putF(re(2)); endl_();
        }
        // fisheye::undistortPoints exactly as ReconstructWithTwoViews calls it (K, D, R float; P = K)
        cv::Mat D = (cv::Mat_<float>(4, 1) << params[ci][4], params[ci][5], params[ci][6], params[ci][7]);
        cv::Mat R = cv::Mat::eye(3, 3, CV_32F);
        cv::Mat K = cam->toK();
        vector<cv::Point2f> und = pts;
        cv::fisheye::undistortPoints(und, und, K, D, R, K);
        for (size_t i = 0; i < pts.size(); i++) {
            tag("FUND"); putI(ci); putF(pts[i].x); putF(pts[i].y);
            putF(und[i].x); putF(und[i].y); endl_();
        }
    }

    // MARK: TriangulateMatches and epipolarConstrain
    {
        // TUM-VI Stereo.T_c1_c2
        Eigen::Matrix4f Tc1c2;
        Tc1c2 << 0.999999445773493f, 0.000791687752817f, 0.000694034010224f, 0.101063427414194f,
                 -0.000823363992158f, 0.998899461915674f, 0.046895490788700f, 0.001946204678584f,
                 -0.000656143613644f, -0.046896036240590f, 0.998899560146304f, 0.001015350132563f,
                 0.f, 0.f, 0.f, 1.f;
        const int pairs[5][2] = {{0, 1}, {2, 3}, {4, 5}, {0, 0}, {1, 6}};
        const float sig[5] = {1.f, 1.44f, 2.0736f, 2.985984f, 4.2998164f};
        for (int pi = 0; pi < 5; pi++) {
            KannalaBrandt8* c1 = cams[pairs[pi][0]];
            KannalaBrandt8* c2 = cams[pairs[pi][1]];
            const int n = N(8000);
            for (int k = 0; k < n; k++) {
                Eigen::Matrix3f R12;
                Eigen::Vector3f t12;
                if (pi == 0 && k % 2 == 0) {
                    R12 = Tc1c2.block<3, 3>(0, 0);
                    t12 = Tc1c2.block<3, 1>(0, 3);
                } else {
                    R12 = randRot(k % 3 == 0 ? 0.05 : 0.6);
                    Eigen::Vector3d t(gauss(), gauss(), gauss());
                    t12 = (t.normalized() * urange(0.02, 1.0)).cast<float>();
                }
                // a point in camera 1, then in camera 2 (p1 = R12 p2 + t12)
                Eigen::Vector3d P1 = dirPoint(urand() < 0.2 ? urange(1.3, 1.7) : urange(0, 1.4), urange(-M_PI, M_PI),
                                              exp(urange(log(0.1), log(urand() < 0.1 ? 1000.0 : 30.0))));
                Eigen::Vector3f p1 = P1.cast<float>();
                Eigen::Vector3f p2 = R12.transpose() * (p1 - t12);
                Eigen::Vector2f u1 = c1->project(p1), u2 = c2->project(p2);
                const double noise = urange(0.0, 2.5);
                float x1 = u1(0) + (float)(noise * gauss()), y1 = u1(1) + (float)(noise * gauss());
                float x2 = u2(0) + (float)(noise * gauss()), y2 = u2(1) + (float)(noise * gauss());
                if (urand() < 0.1) { x2 = (float)urange(0, camW[pairs[pi][1]]); y2 = (float)urange(0, camW[pairs[pi][1]]); }
                const float sigmaLevel = sig[k % 5], unc = sig[(k / 5) % 5];
                emitTrim(cams, pairs[pi][0], pairs[pi][1], x1, y1, x2, y2, R12, t12, sigmaLevel, unc);
            }
            // matches whose ray parallax is within about 1 float ulp of the 0.9998 threshold (cos):
            // these catch any difference in the dot product and the norms
            const int ne = N(4000);
            for (int k = 0; k < ne; k++) {
                Eigen::Matrix3f R12 = randRot(0.6);
                Eigen::Vector3d t(gauss(), gauss(), gauss());
                Eigen::Vector3f t12 = (t.normalized() * urange(0.02, 1.0)).cast<float>();
                Eigen::Vector3d P1 = dirPoint(urange(0, 1.3), urange(-M_PI, M_PI), 1.0);
                Eigen::Vector2f u1 = c1->project(Eigen::Vector3f(P1.cast<float>()));
                Eigen::Vector3d r1 = c1->unprojectEig(cv::Point2f(u1(0), u1(1))).cast<double>().normalized();
                Eigen::Vector3d r21 = rotateAway(r1, acos(0.9998) + urange(-3e-6, 3e-6));
                Eigen::Vector3d r2 = R12.cast<double>().transpose() * r21;
                if (r2(2) < 0.2) { k--; continue; }
                Eigen::Vector2f u2 = c2->project(Eigen::Vector3f(r2.cast<float>()));
                emitTrim(cams, pairs[pi][0], pairs[pi][1], u1(0), u1(1), u2(0), u2(1), R12, t12, sig[k % 5], sig[(k / 5) % 5]);
            }
        }
    }

    // MARK: Eigen M.row(2).dot(v) for a 3x3 float matrix (the z tests of matchAndtriangulate and
    // TriangulateMatches), checked against the port's kb8RowDot
    for (int k = 0; k < N(100000); k++) {
        Eigen::Matrix3f M = k % 2 ? randRot(3.0) : Eigen::Matrix3f(Eigen::Matrix3d::Random().cast<float>() * (float)urange(0.1, 100));
        Eigen::Vector3f v((float)(gauss() * 10), (float)(gauss() * 10), (float)(gauss() * 10));
        float d = M.row(2).dot(v);
        tag("ROWDOT");
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(M(r, c));
        putF(v(0)); putF(v(1)); putF(v(2)); putF(d); endl_();
    }

    // MARK: matchAndtriangulate
    {
        const int pairs[4][2] = {{0, 1}, {2, 3}, {4, 5}, {1, 0}};
        const float sig[5] = {1.f, 1.44f, 2.0736f, 2.985984f, 4.2998164f};
        for (int pi = 0; pi < 4; pi++) {
            KannalaBrandt8* c1 = cams[pairs[pi][0]];
            KannalaBrandt8* c2 = cams[pairs[pi][1]];
            const int n = N(8000);
            for (int k = 0; k < n; k++) {
                Eigen::Quaternionf q1 = randQuat();
                Eigen::Vector3f t1((float)urange(-3, 3), (float)urange(-3, 3), (float)urange(-3, 3));
                Sophus::SE3f Tcw1(q1, t1);
                // camera 2 near camera 1
                Eigen::Quaternionf dq(Eigen::AngleAxisf((float)urange(-0.5, 0.5),
                                                        Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()).normalized()));
                Eigen::Quaternionf q2 = (dq * q1);
                q2.coeffs() *= (float)urange(0.95, 1.05);
                Eigen::Vector3f t2 = t1 + Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()) * (float)urange(0.01, 0.5);
                Sophus::SE3f Tcw2(q2, t2);
                // a world point in front of camera 1
                Eigen::Vector3d Pc1 = dirPoint(urand() < 0.2 ? urange(1.3, 1.7) : urange(0, 1.4), urange(-M_PI, M_PI),
                                               exp(urange(log(0.1), log(urand() < 0.1 ? 1000.0 : 30.0))));
                Eigen::Vector3f Pw = Tcw1.inverse() * Pc1.cast<float>();
                Eigen::Vector2f u1 = c1->project(Eigen::Vector3f(Tcw1 * Pw)), u2 = c2->project(Eigen::Vector3f(Tcw2 * Pw));
                const double noise = urange(0.0, 2.5);
                float x1 = u1(0) + (float)(noise * gauss()), y1 = u1(1) + (float)(noise * gauss());
                float x2 = u2(0) + (float)(noise * gauss()), y2 = u2(1) + (float)(noise * gauss());
                if (urand() < 0.1) { x2 = (float)urange(0, camW[pairs[pi][1]]); y2 = (float)urange(0, camW[pairs[pi][1]]); }
                const float s1 = sig[k % 5], s2 = sig[(k / 5) % 5];
                emitMat(cams, pairs[pi][0], pairs[pi][1], x1, y1, x2, y2, q1, t1, q2, t2, s1, s2);
            }
            // parallax within about 1 float ulp of the threshold
            const int ne = N(4000);
            for (int k = 0; k < ne; k++) {
                Eigen::Quaternionf q1 = randQuat();
                Eigen::Vector3f t1((float)urange(-3, 3), (float)urange(-3, 3), (float)urange(-3, 3));
                Eigen::Quaternionf dq(Eigen::AngleAxisf((float)urange(-0.5, 0.5),
                                                        Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()).normalized()));
                Eigen::Quaternionf q2 = dq * q1;
                Eigen::Vector3f t2 = t1 + Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()) * (float)urange(0.01, 0.5);
                Sophus::SE3f Tcw1(q1, t1), Tcw2(q2, t2);
                Eigen::Vector3d P1 = dirPoint(urange(0, 1.3), urange(-M_PI, M_PI), 1.0);
                Eigen::Vector2f u1 = c1->project(Eigen::Vector3f(P1.cast<float>()));
                Eigen::Vector3d r1 = c1->unprojectEig(cv::Point2f(u1(0), u1(1))).cast<double>();
                Eigen::Vector3d ray1 = (Tcw1.rotationMatrix().transpose().cast<double>() * r1).normalized();
                Eigen::Vector3d ray2 = rotateAway(ray1, acos(0.9998) + urange(-3e-6, 3e-6));
                Eigen::Vector3d r2 = Tcw2.rotationMatrix().cast<double>() * ray2;
                if (r2(2) < 0.2 * r2.norm()) { k--; continue; }
                Eigen::Vector2f u2 = c2->project(Eigen::Vector3f(r2.cast<float>()));
                emitMat(cams, pairs[pi][0], pairs[pi][1], u1(0), u1(1), u2(0), u2(1), q1, t1, q2, t2, sig[k % 5], sig[(k / 5) % 5]);
            }
        }
    }

    // MARK: ReconstructWithTwoViews on synthetic two-view scenes
    {
        const int camsTV[5] = {0, 2, 3, 4, 5};
        const int nScenes = max(5, N(40));
        for (int s = 0; s < nScenes; s++) {
            const int ci = camsTV[s % 5];
            KannalaBrandt8* cam = cams[ci];
            // T21: camera 1 -> camera 2
            Eigen::Matrix3f R21 = randRot(0.2);
            Eigen::Vector3d tdir(gauss(), gauss(), gauss());
            Eigen::Vector3f t21 = (tdir.normalized() * urange(0.1, 0.6)).cast<float>();
            const int n = (int)urange(120, 400);
            const double noise = urange(0.0, 1.5);
            const double maxTheta = urange(0.6, 1.4);
            vector<cv::KeyPoint> k1, k2;
            vector<int> matches;
            for (int i = 0; i < n; i++) {
                Eigen::Vector3f p1, p2;
                int tries = 0;
                do {
                    p1 = dirPoint(urange(0, maxTheta), urange(-M_PI, M_PI), urange(1.0, 8.0)).cast<float>();
                    p2 = R21 * p1 + t21;
                } while (p2(2) < 0.3f && ++tries < 50);
                Eigen::Vector2f u1 = cam->project(p1), u2 = cam->project(p2);
                float x1 = u1(0) + (float)(noise * gauss()), y1 = u1(1) + (float)(noise * gauss());
                float x2 = u2(0) + (float)(noise * gauss()), y2 = u2(1) + (float)(noise * gauss());
                if (urand() < 0.1) { x2 = (float)urange(0, camW[ci]); y2 = (float)urange(0, camW[ci]); }
                k1.push_back(kp(x1, y1));
                k2.push_back(kp(x2, y2));
                matches.push_back(urand() < 0.05 ? -1 : i);
            }
            // a few unmatched keypoints in image 2
            for (int i = 0; i < 20; i++) k2.push_back(kp((float)urange(0, camW[ci]), (float)urange(0, camW[ci])));
            // shuffle the indices of image 2 (matches follow)
            for (int i = (int)k2.size() - 1; i > 0; i--) {
                int j = (int)(urand() * (i + 1));
                swap(k2[i], k2[j]);
                for (int& m : matches) { if (m == i) m = j; else if (m == j) m = i; }
            }
            Sophus::SE3f T21;
            vector<cv::Point3f> vP3D;
            vector<bool> vbTri;
            bool ok = cam->ReconstructWithTwoViews(k1, k2, matches, T21, vP3D, vbTri);
            tag("TWOV"); putI(ci); putI(k1.size()); putI(k2.size());
            for (auto& k : k1) { putF(k.pt.x); putF(k.pt.y); }
            for (auto& k : k2) { putF(k.pt.x); putF(k.pt.y); }
            for (int m : matches) putI(m);
            putI(ok);
            Eigen::Matrix<float, 3, 4> M = T21.matrix3x4();
            for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) putF(M(r, c));
            putI(vP3D.size());
            for (auto& p : vP3D) { putF(p.x); putF(p.y); putF(p.z); }
            fprintf(gOut, " ");
            for (bool b : vbTri) fprintf(gOut, "%d", b ? 1 : 0);
            if (vbTri.empty()) fprintf(gOut, "-");
            // ground truth, for the report only
            Eigen::Matrix<float, 3, 4> G;
            G << R21, t21;
            for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) putF(G(r, c));
            endl_();
        }
    }


    // MARK: adversarial edge cases (independent review)
    // Extra cameras: 8 strong distortion (Newton's denominator changes sign), 9 k0 = -0.33 (the
    // derivative vanishes near theta = 1), 10 fx = 1e4 with cx = cy = 0 (theta_d around 1e-8 is
    // reachable), 11 negative fx, 12 the default constructor (all parameters 0), 13 large positive
    // k, 14 k0 = -0.2 (r(theta) peaks at 0.86 < pi/2: no root, Newton cannot converge).
    // Records: CAM (kind 3 = default constructor), ISEQ, PROJ / PROJD on special points (signed
    // zeros, subnormals, overflow, inf, NaN, behind the camera), UNPROJ / FUND on special pixels
    // (NaN, inf, the 1e-8 branch, the pi/2 clamp, radial sweeps), TRIM / MAT on degenerate geometry
    // (t = 0, far points, equal poses, corner pixels). Where the 4x4 system of Triangulate is not
    // finite, Eigen's V is uninitialised in the C++: those cases are written as TRIMNF / MATNF and
    // only the port's result (NaN, rejected by the callers) is checked.
    {
        vector<vector<float>> ep = {
            {190.f, 190.f, 255.f, 256.f, -0.5f, 0.3f, -0.2f, 0.05f},
            {190.f, 190.f, 255.f, 256.f, -0.33f, 0.f, 0.f, 0.f},
            {1e4f, 1e4f, 0.f, 0.f, 0.0035f, 0.0007f, -0.002f, 0.0002f},
            {-190.f, 190.f, 255.f, 256.f, 0.0035f, 0.0007f, -0.002f, 0.0002f},
            {0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f},
            {190.f, 190.f, 255.f, 256.f, 0.5f, 0.5f, 0.5f, 0.5f},
            {190.f, 190.f, 255.f, 256.f, -0.2f, 0.f, 0.f, 0.f}};
        for (size_t e = 0; e < ep.size(); e++) {
            const int id = (int)cams.size();
            if (id == 12) {
                cams.push_back(new KannalaBrandt8());
                tag("CAM"); putI(id); putI(3); putI(-1);
            } else {
                cams.push_back(new KannalaBrandt8(ep[e]));
                tag("CAM"); putI(id); putI(0); putI(-1);
            }
            for (int i = 0; i < 8; i++) putF(cams[id]->getParameter(i));
            putF(cams[id]->GetPrecision()); endl_();
            params.push_back(ep[e]);
            camW.push_back(512.f);
        }
        const int nAll = (int)cams.size();
        for (int i = 8; i < nAll; i++) {
            Eigen::Matrix3f K = cams[i]->toK_();
            tag("TOK"); putI(i);
            for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(K(r, c));
            putF(cams[i]->uncertainty2(Eigen::Vector2d(1, 2))); endl_();
            for (int j = 0; j < nAll; j++) {
                tag("ISEQ"); putI(i); putI(j); putI(cams[i]->IsEqual(cams[j])); endl_();
                tag("ISEQ"); putI(j); putI(i); putI(cams[j]->IsEqual(cams[i])); endl_();
            }
        }

        const float inf = std::numeric_limits<float>::infinity(), qnan = std::numeric_limits<float>::quiet_NaN();
        const float sub = std::numeric_limits<float>::denorm_min();
        vector<Eigen::Vector3d> sp = {
            {-0.0, 0.0, 1}, {0.0, -0.0, 1}, {-0.0, -0.0, 1}, {-0.0, -0.0, -1}, {0, 0, -0.0}, {-0.0, -0.0, -0.0},
            {1e-40, 0, 1}, {sub, sub, sub}, {sub, 0, 0}, {1e-20, 1e-20, 1e-30}, {1e20, 1e20, 1}, {1e30, 0, 1},
            {3e38, 3e38, 1}, {1, 1, 1e30}, {inf, 0, 1}, {0, 0, inf}, {inf, inf, inf}, {1, 1, -inf},
            {qnan, 0, 1}, {0, 0, qnan}, {1, 2, -1e-30}, {-1, 0, -1e-3}, {0, 1, -1}, {1e-3, 0, -1},
            {1e200, 0, 1}, {1e-200, 0, 1}, {1e-200, 1e-200, 1e-200}, {0.5, 0.5, 1e-300}};
        for (int ci = 0; ci < nAll; ci++) {
            KannalaBrandt8* cam = cams[ci];
            const int nb = ci < 8 ? 100 : 600;
            for (int k = 0; k < (int)sp.size() + nb; k++) {
                Eigen::Vector3d P;
                if (k < (int)sp.size()) P = sp[k];
                else if (k % 3 == 0) P = dirPoint(urange(1.75, M_PI), urange(-M_PI, M_PI), exp(urange(log(1e-3), log(1e4))));
                else if (k % 3 == 1) P = dirPoint(M_PI / 2 + urange(-1e-6, 1e-6), urange(-M_PI, M_PI), 1.0);
                else P = dirPoint(urange(0, 1e-6), urange(-M_PI, M_PI), exp(urange(log(1e-3), log(1e4))));
                cv::Point3f p3((float)P.x(), (float)P.y(), (float)P.z());
                Eigen::Vector3f pf(p3.x, p3.y, p3.z);
                tag("PROJ"); putI(ci); putF(p3.x); putF(p3.y); putF(p3.z);
                cv::Point2f a = cam->project(p3);
                Eigen::Vector2f b = cam->project(pf);
                Eigen::Vector2f c = cam->projectMat(p3);
                putF(a.x); putF(a.y); putF(b(0)); putF(b(1)); putF(c(0)); putF(c(1)); endl_();
                tag("PROJD"); putI(ci); putD(P.x()); putD(P.y()); putD(P.z());
                Eigen::Vector2d e = cam->project(P);
                Eigen::Matrix<double, 2, 3> J = cam->projectJac(P);
                putD(e(0)); putD(e(1));
                for (int r = 0; r < 2; r++) for (int cc = 0; cc < 3; cc++) putD(J(r, cc));
                endl_();
            }
        }

        for (int ci = 0; ci < nAll; ci++) {
            KannalaBrandt8* cam = cams[ci];
            const vector<float>& p = params[ci];
            vector<cv::Point2f> pts = {{qnan, 0}, {0, qnan}, {inf, 0}, {-inf, 5}, {inf, inf}, {1e30f, -1e30f},
                                       {-1e30f, 0}, {3e38f, 3e38f}, {p[2], p[3]}, {-0.f, -0.f}};
            // the principal point and a few ulps around it
            for (int d = -4; d <= 4; d++) {
                pts.push_back(cv::Point2f(nextafterf(p[2], d < 0 ? -inf : inf), p[3]));
                float x = p[2];
                for (int s = 0; s < abs(d); s++) x = nextafterf(x, d < 0 ? -inf : inf);
                pts.push_back(cv::Point2f(x, p[3]));
                pts.push_back(cv::Point2f(p[2], x - p[2] + p[3]));
            }
            // theta_d around the 1e-8 branch (reachable where cx = 0 and fx = 1e4): pixels around fx * 1e-8
            {
                float u0 = (float)(fabs(p[0]) * 1e-8) + p[2];
                for (int s = -40; s <= 40; s++) {
                    float u = u0;
                    for (int t = 0; t < abs(s); t++) u = nextafterf(u, s < 0 ? -inf : inf);
                    pts.push_back(cv::Point2f(u, p[3]));
                    pts.push_back(cv::Point2f(2 * p[2] - u, p[3]));
                }
            }
            // theta_d around the clamp at pi/2: u = cx + fx * pi/2 +- a few ulps
            {
                float u0 = p[2] + p[0] * (float)(M_PI / 2);
                for (int s = -20; s <= 20; s++) {
                    float u = u0;
                    for (int t = 0; t < abs(s); t++) u = nextafterf(u, s < 0 ? -inf : inf);
                    pts.push_back(cv::Point2f(u, p[3]));
                }
            }
            // radial sweep: theta_d from 0 to 2.5 in random directions
            for (int k = 0; k < (ci < 8 ? 300 : 3000); k++) {
                double td = urange(0, 2.5), a = urange(-M_PI, M_PI);
                pts.push_back(cv::Point2f((float)(p[2] + p[0] * td * cos(a)), (float)(p[3] + p[1] * td * sin(a))));
            }
            for (const cv::Point2f& q : pts) {
                cv::Point3f r = cam->unproject(q);
                Eigen::Vector3f re = cam->unprojectEig(q);
                tag("UNPROJ"); putI(ci); putF(q.x); putF(q.y);
                putF(r.x); putF(r.y); putF(r.z); putF(re(0)); putF(re(1)); putF(re(2)); endl_();
            }
            cv::Mat D = (cv::Mat_<float>(4, 1) << p[4], p[5], p[6], p[7]);
            cv::Mat R = cv::Mat::eye(3, 3, CV_32F);
            cv::Mat K = cam->toK();
            vector<cv::Point2f> und = pts;
            cv::fisheye::undistortPoints(und, und, K, D, R, K);
            for (size_t i = 0; i < pts.size(); i++) {
                tag("FUND"); putI(ci); putF(pts[i].x); putF(pts[i].y);
                putF(und[i].x); putF(und[i].y); endl_();
            }
        }

        // Is the 4x4 system of KannalaBrandt8::Triangulate finite? (the same expressions as the C++)
        auto finiteA = [](const cv::Point2f& p1, const cv::Point2f& p2, const Eigen::Matrix<float, 3, 4>& T1,
                          const Eigen::Matrix<float, 3, 4>& T2) {
            Eigen::Matrix<float, 4, 4> A;
            A.row(0) = p1.x * T1.row(2) - T1.row(0);
            A.row(1) = p1.y * T1.row(2) - T1.row(1);
            A.row(2) = p2.x * T2.row(2) - T2.row(0);
            A.row(3) = p2.y * T2.row(2) - T2.row(1);
            return A.allFinite();
        };
        const float sig[5] = {1.f, 1.44f, 2.0736f, 2.985984f, 4.2998164f};
        const int tpairs[8][2] = {{0, 1}, {8, 8}, {9, 0}, {14, 14}, {11, 0}, {13, 1}, {0, 14}, {12, 0}};
        int nNF = 0;
        for (int pi = 0; pi < 8; pi++) {
            const int i1 = tpairs[pi][0], i2 = tpairs[pi][1];
            KannalaBrandt8* c1 = cams[i1];
            KannalaBrandt8* c2 = cams[i2];
            for (int k = 0; k < 3000; k++) {
                const int kind = k % 6;
                Eigen::Matrix3f R12 = randRot(0.6);
                if (kind == 2) R12.setIdentity();
                Eigen::Vector3d t(gauss(), gauss(), gauss());
                Eigen::Vector3f t12 = (t.normalized() * urange(0.02, 1.0)).cast<float>();
                if (kind == 0) t12.setZero();
                float x1, y1, x2, y2;
                if (kind == 3) {
                    // corner and far-outside pixels (clamp at pi/2, Newton without a root)
                    x1 = (float)urange(-600, 1100); y1 = (float)urange(-600, 1100);
                    x2 = (float)urange(-600, 1100); y2 = (float)urange(-600, 1100);
                } else {
                    double rho = kind == 1 ? exp(urange(log(1e3), log(1e9))) : exp(urange(log(0.1), log(30.0)));
                    Eigen::Vector3d P1 = dirPoint(urange(0, 1.6), urange(-M_PI, M_PI), rho);
                    Eigen::Vector3f p1 = P1.cast<float>();
                    Eigen::Vector3f p2 = R12.transpose() * (p1 - t12);
                    Eigen::Vector2f u1 = c1->project(p1), u2 = c2->project(p2);
                    x1 = u1(0); y1 = u1(1); x2 = u2(0); y2 = u2(1);
                    if (kind == 2 && k % 12 == 2) { x2 = x1; y2 = y1; }  // the same pixel, R = I
                    if (kind == 4) { float n = (float)urange(0, 3); x1 += n * (float)gauss(); y1 += n * (float)gauss(); }
                }
                // would Triangulate get a non-finite system?
                Eigen::Vector3f r1 = c1->unprojectEig(cv::Point2f(x1, y1)), r2 = c2->unprojectEig(cv::Point2f(x2, y2));
                Eigen::Matrix<float, 3, 4> T1, T2;
                T1 << Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero();
                Eigen::Matrix3f R21 = R12.transpose();
                T2 << R21, -R21 * t12;
                Eigen::Vector3f r21 = R12 * r2;
                const float cosP = r1.dot(r21) / (r1.norm() * r21.norm());
                const bool reach = !(cosP > 0.9998);
                if (reach && !finiteA(cv::Point2f(r1[0], r1[1]), cv::Point2f(r2[0], r2[1]), T1, T2)) {
                    Eigen::Vector3f p3D(-7777.f, -7777.f, -7777.f);
                    float ret = c1->TriangulateMatches(c2, kp(x1, y1), kp(x2, y2), R12, t12, sig[k % 5], sig[(k / 5) % 5], p3D);
                    tag("TRIMNF"); putI(i1); putI(i2); putF(x1); putF(y1); putF(x2); putF(y2);
                    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(R12(r, c));
                    putF(t12(0)); putF(t12(1)); putF(t12(2)); putF(sig[k % 5]); putF(sig[(k / 5) % 5]);
                    putF(ret); endl_();
                    nNF++;
                    continue;
                }
                emitTrim(cams, i1, i2, x1, y1, x2, y2, R12, t12, sig[k % 5], sig[(k / 5) % 5]);
            }
        }
        const int mpairs[7][2] = {{0, 1}, {8, 8}, {14, 0}, {11, 11}, {13, 13}, {0, 9}, {12, 0}};
        for (int pi = 0; pi < 7; pi++) {
            const int i1 = mpairs[pi][0], i2 = mpairs[pi][1];
            KannalaBrandt8* c1 = cams[i1];
            KannalaBrandt8* c2 = cams[i2];
            for (int k = 0; k < 3000; k++) {
                const int kind = k % 5;
                Eigen::Quaternionf q1 = randQuat();
                Eigen::Vector3f t1((float)urange(-3, 3), (float)urange(-3, 3), (float)urange(-3, 3));
                Eigen::Quaternionf q2 = q1;
                Eigen::Vector3f t2 = t1;
                if (kind != 0) {  // kind 0: the same pose twice
                    Eigen::Quaternionf dq(Eigen::AngleAxisf((float)urange(-0.5, 0.5),
                                                            Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()).normalized()));
                    q2 = dq * q1;
                    if (kind != 1)  // kind 1: the same centre, rotated
                        t2 = t1 + Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()) * (float)urange(0.01, 0.5);
                }
                Sophus::SE3f Tcw1(q1, t1), Tcw2(q2, t2);
                float x1, y1, x2, y2;
                if (kind == 3) {
                    x1 = (float)urange(-600, 1100); y1 = (float)urange(-600, 1100);
                    x2 = (float)urange(-600, 1100); y2 = (float)urange(-600, 1100);
                } else {
                    double rho = kind == 4 ? exp(urange(log(1e3), log(1e9))) : exp(urange(log(0.1), log(30.0)));
                    Eigen::Vector3d Pc1 = dirPoint(urange(0, 1.6), urange(-M_PI, M_PI), rho);
                    Eigen::Vector3f Pw = Tcw1.inverse() * Pc1.cast<float>();
                    Eigen::Vector2f u1 = c1->project(Eigen::Vector3f(Tcw1 * Pw)), u2 = c2->project(Eigen::Vector3f(Tcw2 * Pw));
                    x1 = u1(0); y1 = u1(1); x2 = u2(0); y2 = u2(1);
                    if (kind == 0) { x2 += (float)gauss() * 20; y2 += (float)gauss() * 20; }
                }
                // would Triangulate get a non-finite system?
                Eigen::Matrix<float, 3, 4> e1 = Tcw1.matrix3x4(), e2 = Tcw2.matrix3x4();
                Eigen::Matrix3f Rwc1 = e1.block<3, 3>(0, 0).transpose(), Rwc2 = e2.block<3, 3>(0, 0).transpose();
                cv::Point3f a = c1->unproject(cv::Point2f(x1, y1)), b = c2->unproject(cv::Point2f(x2, y2));
                Eigen::Vector3f ray1 = Rwc1 * Eigen::Vector3f(a.x, a.y, a.z), ray2 = Rwc2 * Eigen::Vector3f(b.x, b.y, b.z);
                const float cosP = ray1.dot(ray2) / (ray1.norm() * ray2.norm());
                if (!(cosP > 0.9998) && !finiteA(cv::Point2f(a.x, a.y), cv::Point2f(b.x, b.y), e1, e2)) {
                    Eigen::Vector3f x3D(-7777.f, -7777.f, -7777.f);
                    bool ok = c1->matchAndtriangulate(kp(x1, y1), kp(x2, y2), c2, Tcw1, Tcw2, sig[k % 5], sig[(k / 5) % 5], x3D);
                    tag("MATNF"); putI(i1); putI(i2); putF(x1); putF(y1); putF(x2); putF(y2);
                    putF(q1.x()); putF(q1.y()); putF(q1.z()); putF(q1.w()); putF(t1(0)); putF(t1(1)); putF(t1(2));
                    putF(q2.x()); putF(q2.y()); putF(q2.z()); putF(q2.w()); putF(t2(0)); putF(t2(1)); putF(t2(2));
                    putF(sig[k % 5]); putF(sig[(k / 5) % 5]); putI(ok); endl_();
                    nNF++;
                    continue;
                }
                emitMat(cams, i1, i2, x1, y1, x2, y2, q1, t1, q2, t2, sig[k % 5], sig[(k / 5) % 5]);
            }
        }
        fprintf(stderr, "oracle: %d edge cases with a non-finite triangulation system\n", nNF);

        // ReconstructWithTwoViews with 20% of the keypoints far outside the image (undistortPoints
        // returns -1e6 or huge values for them), on cameras 0, 8 and 14
        const int camsTV[3] = {0, 8, 14};
        for (int s = 0; s < 9; s++) {
            const int ci = camsTV[s % 3];
            KannalaBrandt8* cam = cams[ci];
            Eigen::Matrix3f R21 = randRot(0.2);
            Eigen::Vector3d tdir(gauss(), gauss(), gauss());
            Eigen::Vector3f t21 = (tdir.normalized() * urange(0.1, 0.6)).cast<float>();
            const int n = (int)urange(150, 300);
            vector<cv::KeyPoint> k1, k2;
            vector<int> matches;
            for (int i = 0; i < n; i++) {
                Eigen::Vector3f p1, p2;
                int tries = 0;
                do {
                    p1 = dirPoint(urange(0, 1.0), urange(-M_PI, M_PI), urange(1.0, 8.0)).cast<float>();
                    p2 = R21 * p1 + t21;
                } while (p2(2) < 0.3f && ++tries < 50);
                Eigen::Vector2f u1 = cam->project(p1), u2 = cam->project(p2);
                float x1 = u1(0) + (float)(0.5 * gauss()), y1 = u1(1) + (float)(0.5 * gauss());
                float x2 = u2(0) + (float)(0.5 * gauss()), y2 = u2(1) + (float)(0.5 * gauss());
                if (urand() < 0.2) {
                    double a = urange(-M_PI, M_PI), rr = 190 * urange(1.5, 6.0);
                    x2 = (float)(255 + rr * cos(a)); y2 = (float)(256 + rr * sin(a));
                }
                k1.push_back(kp(x1, y1));
                k2.push_back(kp(x2, y2));
                matches.push_back(i);
            }
            Sophus::SE3f T21;
            vector<cv::Point3f> vP3D;
            vector<bool> vbTri;
            bool ok = cam->ReconstructWithTwoViews(k1, k2, matches, T21, vP3D, vbTri);
            tag("TWOV"); putI(ci); putI(k1.size()); putI(k2.size());
            for (auto& k : k1) { putF(k.pt.x); putF(k.pt.y); }
            for (auto& k : k2) { putF(k.pt.x); putF(k.pt.y); }
            for (int m : matches) putI(m);
            putI(ok);
            Eigen::Matrix<float, 3, 4> M = T21.matrix3x4();
            for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) putF(M(r, c));
            putI(vP3D.size());
            for (auto& p : vP3D) { putF(p.x); putF(p.y); putF(p.z); }
            fprintf(gOut, " ");
            for (bool b : vbTri) fprintf(gOut, "%d", b ? 1 : 0);
            if (vbTri.empty()) fprintf(gOut, "-");
            Eigen::Matrix<float, 3, 4> G;
            G << R21, t21;
            for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) putF(G(r, c));
            endl_();
        }
    }

    fclose(gOut);
    fprintf(stderr, "oracle: wrote %s\n", argv[1]);
    return 0;
}
